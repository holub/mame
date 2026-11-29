// license:BSD-3-Clause
// copyright-holders:Andrei I. Holub
/**
 * nld_ne555_da.hxx
 *
 *  NE555 astable whose timing capacitor is charged by a current source
 *  that a resistor D/A on five logic inputs controls: the motor sound
 *  oscillator B3 of the Atari Indy 4 car board.
 *
 *      A ---|>o--- RA ---+
 *      B ---|>o--- RB ---+
 *      C ---|>o--- RC ---+---- base of Q1 (PNP)        +5V
 *      D ---|>o--- RD ---+     |                  R22 + RPOT (emitter)
 *      E ----------- RE ---+     |                       |
 *          +5V -- RG -- CR1 ----+                  Q1   |
 *          C3 from the node to GND                   collector
 *                                              R21    |
 *      THRES -----------------------------------------+--- C5 --- GND
 *
 *  A..E are the inverted speed bits 1..5 (TTL level high when the bit
 *  is clear); bit 5 needs no inverter, its flip-flop has a Q-bar output.
 *  The node voltage is the conductance-weighted mean of the input levels
 *  and of VCC less the CR1 drop; C3 low-passes it
 *  with the node's source resistance. Q1's emitter current follows from the
 *  diode equation. C5 charges linearly with it from VCC/3 - V_CR2 (CR2 sits
 *  in series with the trigger input) to 2 VCC/3 and discharges through R21
 *  into the open collector DIS pin. Q is high while charging.
 */

#ifndef NLDEV_NE555_DA_HXX_
#define NLDEV_NE555_DA_HXX_

#include "nl_base.h"
#include "nl_factory.h"

#include <algorithm>
#include <cmath>

namespace netlist::devices
{

	NETLIB_OBJECT(NE555_DA)
	{
		NETLIB_CONSTRUCTOR(NE555_DA)
		, m_I(*this, {"A", "B", "C", "D", "E"}, NETLIB_DELEGATE(inputs))
		, m_FB(*this, "FB", NETLIB_DELEGATE(fb))
		, m_Q(*this, "Q")
		, m_VCC(*this, "VCC", nlconst::magic(5.0))
		, m_RA(*this, "RA", nlconst::magic(4.7e6))
		, m_RB(*this, "RB", nlconst::magic(2.2e6))
		, m_RC(*this, "RC", nlconst::magic(1.0e6))
		, m_RD(*this, "RD", nlconst::magic(470e3))
		, m_RE(*this, "RE", nlconst::magic(220e3))
		, m_RG(*this, "RG", nlconst::magic(68e3))
		, m_C3(*this, "C3", nlconst::magic(10e-6))
		, m_VD(*this, "VD", nlconst::magic(0.45))       // CR1
		, m_VOH(*this, "VOH", nlconst::magic(3.7))
		, m_VOL(*this, "VOL", nlconst::magic(0.15))
		, m_REMIT(*this, "REMIT", nlconst::magic(10e3)) // R22
		, m_RPOT(*this, "RPOT", nlconst::magic(62.5e3)) // MOTOR FREQ pot
		, m_IS(*this, "IS", nlconst::magic(8.2e-15))    // Q1, VBE 0.6 V at 100 uA
		, m_C5(*this, "C5", nlconst::magic(10e-9))
		, m_R21(*this, "R21", nlconst::magic(10e3))
		, m_VD2(*this, "VD2", nlconst::magic(0.4))      // CR2
		, m_VDIS(*this, "VDIS", nlconst::magic(0.1))
		, m_target(*this, "m_target", nlconst::zero())
		, m_VB(*this, "m_VB", nlconst::zero())
		, m_t_last(*this, "m_t_last", netlist_time_ext())
		, m_started(*this, "m_started", false)
		{
			connect("FB", "Q");
		}

	private:
		NETLIB_RESETI()
		{
			update_param();
			m_VB = m_target = da_voltage();
			m_t_last = netlist_time_ext();
			m_started = false;
			m_Q.initial(1);
		}

		// called on every parameter change, also from outside the queue
		NETLIB_UPDATE_PARAMI()
		{
			const double rg(m_RG());
			m_gsum = 1.0 / rg;
			for (double const r : { double(m_RA()), double(m_RB()), double(m_RC()), double(m_RD()), double(m_RE()) })
				m_gsum += 1.0 / r;
			m_tau3 = m_C3() / m_gsum;

			const double vth(2.0 * m_VCC() / 3.0);
			const double vtr(m_VCC() / 3.0 - m_VD2());
			m_dv = vth - vtr;
			m_t_dis = m_R21() * m_C5() * std::log((vth - m_VDIS()) / (vtr - m_VDIS()));
		}

		NETLIB_HANDLERI(inputs)
		{
			advance();
			m_target = da_voltage();
		}

		NETLIB_HANDLERI(fb)
		{
			advance();
			if (!m_started)
			{
				// startup runs every handler once at time zero; the node
				// starts at the D/A voltage when the first period begins
				m_VB = m_target;
				m_started = exec().time() > netlist_time_ext();
			}
			if (m_FB())
				m_Q.push(0, netlist_time::from_double(m_C5() * m_dv / emitter_current()));
			else
				m_Q.push(1, netlist_time::from_double(m_t_dis));
		}

		// the base node moves towards the D/A voltage with tau = C3 / G
		void advance() noexcept
		{
			const netlist_time_ext now(exec().time());
			const double dt((now - m_t_last()).as_double());
			if (dt > 0.0)
				m_VB = static_cast<nl_fptype>(m_target() + (m_VB() - m_target()) * std::exp(-dt / m_tau3));
			m_t_last = now;
		}

		// conductance-weighted mean of the five input levels and the RG branch
		nl_fptype da_voltage() const noexcept
		{
			double num((m_VCC() - m_VD()) / double(m_RG()));
			const double r[5] = { m_RA(), m_RB(), m_RC(), m_RD(), m_RE() };
			for (std::size_t i = 0; i < 5; i++)
				num += (m_I[i]() ? m_VOH() : m_VOL()) / r[i];
			return static_cast<nl_fptype>(num / m_gsum);
		}

		// (VCC - VB) = VBE(I) + I * (R22 + RPOT), VBE from the diode equation
		double emitter_current() const noexcept
		{
			constexpr double VT = 0.02585;
			const double avail(m_VCC() - m_VB());
			const double re(m_REMIT() + m_RPOT());
			const double vbe0 = VT * std::log(100e-6 / m_IS());
			double i((avail - vbe0) / re);
			if (i <= 0.0)
				return 1e-9;
			// Newton on VT ln(i/Is) + i re - avail, concave: converges from any start
			for (int n = 0; n < 4; n++)
			{
				const double vbe(VT * std::log(i / m_IS()));
				i -= (vbe + i * re - avail) / (VT / i + re);
				i = std::max(i, 1e-12);
			}
			return i;
		}

		object_array_t<logic_input_t, 5> m_I;
		logic_input_t m_FB;
		logic_output_t m_Q;

		param_fp_t m_VCC;
		param_fp_t m_RA;
		param_fp_t m_RB;
		param_fp_t m_RC;
		param_fp_t m_RD;
		param_fp_t m_RE;
		param_fp_t m_RG;
		param_fp_t m_C3;
		param_fp_t m_VD;
		param_fp_t m_VOH;
		param_fp_t m_VOL;
		param_fp_t m_REMIT;
		param_fp_t m_RPOT;
		param_fp_t m_IS;
		param_fp_t m_C5;
		param_fp_t m_R21;
		param_fp_t m_VD2;
		param_fp_t m_VDIS;

		state_var<nl_fptype> m_target;
		state_var<nl_fptype> m_VB;
		state_var<netlist_time_ext> m_t_last;
		state_var<bool> m_started;

		double m_gsum;
		double m_tau3;
		double m_dv;
		double m_t_dis;
	};

} // namespace netlist::devices

#endif // NLDEV_NE555_DA_HXX_
