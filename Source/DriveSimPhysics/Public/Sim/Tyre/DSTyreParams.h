#pragma once

// Magic Formula 6.1 coefficients, as named in the MF-Tyre .tir standard (Pacejka, Tyre and Vehicle
// Dynamics, 3rd ed., ch. 4). Loaded from Data/Tyres/*.tir by ParseTir(); Docs/Physics/04-tyres.md.
// Members are named after their .tir keys. Turn-slip (PDXP*, PKYP* ...) and Mx (QSX*) terms are not read.
// Pure C++.

#include <string>
#include <string_view>

namespace DS
{
	struct FDSMagicFormulaParams
	{
		// [DIMENSION], [OPERATING_CONDITIONS], [MODEL], [VERTICAL]
		double UNLOADED_RADIUS = 0.3;
		double WIDTH = 0.25;
		double ASPECT_RATIO = 0.4;
		double RIM_RADIUS = 0.24;
		double NOMPRES = 220000.0;
		double INFLPRES = 220000.0;
		double FNOMIN = 4000.0;
		double LONGVL = 16.7;
		double VXLOW = 1.0;      // m/s: offsets (SH, SV) fade out below this speed

		// Valid ranges of the fit ([*_RANGE] sections). Inputs are clamped to them; above FZMAX the forces
		// scale in proportion to the load, because the load terms extrapolate badly (Kxk turns negative).
		double FZMIN = 0.0, FZMAX = 1.0e9;
		double KPUMIN = -1.0, KPUMAX = 1.0;
		double ALPMIN = -1.5, ALPMAX = 1.5;
		double CAMMIN = -1.0, CAMMAX = 1.0;
		double PRESMIN = 0.0, PRESMAX = 1.0e9;

		// [SCALING_COEFFICIENTS]
		double LFZO = 1.0, LCX = 1.0, LMUX = 1.0, LEX = 1.0, LKX = 1.0, LHX = 1.0, LVX = 1.0;
		double LCY = 1.0, LMUY = 1.0, LEY = 1.0, LKY = 1.0, LKYC = 1.0, LHY = 1.0, LVY = 1.0;
		double LTR = 1.0, LRES = 1.0, LXAL = 1.0, LYKA = 1.0, LVYKA = 1.0, LS = 1.0;
		double LMY = 1.0, LKZC = 1.0;
		double LMUV = 0.0; // speed decay of mu (MF 6.1)

		// [LONGITUDINAL_COEFFICIENTS]
		double PCX1 = 1.65;
		double PDX1 = 1.0, PDX2 = 0.0, PDX3 = 0.0;
		double PEX1 = 0.0, PEX2 = 0.0, PEX3 = 0.0, PEX4 = 0.0;
		double PKX1 = 20.0, PKX2 = 0.0, PKX3 = 0.0;
		double PHX1 = 0.0, PHX2 = 0.0;
		double PVX1 = 0.0, PVX2 = 0.0;
		double PPX1 = 0.0, PPX2 = 0.0, PPX3 = 0.0, PPX4 = 0.0;
		double RBX1 = 10.0, RBX2 = 0.0, RBX3 = 0.0;
		double RCX1 = 1.0;
		double REX1 = 0.0, REX2 = 0.0;
		double RHX1 = 0.0;

		// [ROLLING_COEFFICIENTS]
		double QSY1 = 0.01, QSY2 = 0.0, QSY3 = 0.0, QSY4 = 0.0, QSY5 = 0.0, QSY6 = 0.0, QSY7 = 0.0, QSY8 = 0.0;

		// [LATERAL_COEFFICIENTS]
		double PCY1 = 1.3;
		double PDY1 = 1.0, PDY2 = 0.0, PDY3 = 0.0;
		double PEY1 = 0.0, PEY2 = 0.0, PEY3 = 0.0, PEY4 = 0.0, PEY5 = 0.0;
		double PKY1 = -20.0, PKY2 = 1.0, PKY3 = 0.0, PKY4 = 2.0, PKY5 = 0.0, PKY6 = 0.0, PKY7 = 0.0;
		double PHY1 = 0.0, PHY2 = 0.0;
		double PVY1 = 0.0, PVY2 = 0.0, PVY3 = 0.0, PVY4 = 0.0;
		double PPY1 = 0.0, PPY2 = 0.0, PPY3 = 0.0, PPY4 = 0.0, PPY5 = 0.0;
		double RBY1 = 10.0, RBY2 = 0.0, RBY3 = 0.0, RBY4 = 0.0;
		double RCY1 = 1.0;
		double REY1 = 0.0, REY2 = 0.0;
		double RHY1 = 0.0, RHY2 = 0.0;
		double RVY1 = 0.0, RVY2 = 0.0, RVY3 = 0.0, RVY4 = 0.0, RVY5 = 0.0, RVY6 = 0.0;

		// [ALIGNING_COEFFICIENTS]
		double QBZ1 = 10.0, QBZ2 = 0.0, QBZ3 = 0.0, QBZ4 = 0.0, QBZ5 = 0.0, QBZ9 = 0.0, QBZ10 = 0.0;
		double QCZ1 = 1.1;
		double QDZ1 = 0.1, QDZ2 = 0.0, QDZ3 = 0.0, QDZ4 = 0.0, QDZ6 = 0.0, QDZ7 = 0.0, QDZ8 = 0.0, QDZ9 = 0.0, QDZ10 = 0.0, QDZ11 = 0.0;
		double QEZ1 = 0.0, QEZ2 = 0.0, QEZ3 = 0.0, QEZ4 = 0.0, QEZ5 = 0.0;
		double QHZ1 = 0.0, QHZ2 = 0.0, QHZ3 = 0.0, QHZ4 = 0.0;
		double PPZ1 = 0.0, PPZ2 = 0.0;
		double SSZ1 = 0.0, SSZ2 = 0.0, SSZ3 = 0.0, SSZ4 = 0.0;

		// [STRUCTURAL] carcass stiffness, N/m, for the relaxation lengths (Phase 3.3). 0 turns the transient model off.
		double LONGITUDINAL_STIFFNESS = 0.0, LATERAL_STIFFNESS = 0.0;
		double PCFX1 = 0.0, PCFX2 = 0.0, PCFX3 = 0.0;
		double PCFY1 = 0.0, PCFY2 = 0.0, PCFY3 = 0.0;

		// [VERTICAL] pressure effect on the vertical stiffness, Cz ~ (1 + PFZ1 dpi) (Phase 3.4)
		double PFZ1 = 0.0;
	};

	struct FDSTirParseResult
	{
		bool bOk = false;
		int NumValues = 0;     // keys matched to a member
		std::string Error;     // first problem when !bOk
	};

	// Reads the ini-style .tir text: "[SECTION]" headers, "KEY = value $comment" lines, '$' and '!' comment lines.
	// Keys the struct does not hold are skipped; quoted string values (FILE_TYPE, TYRESIDE ...) are ignored.
	// Fails on a malformed number, on FITTYP other than 61 or 62, or when a dimension key is missing.
	DRIVESIMPHYSICS_API FDSTirParseResult ParseTir(std::string_view Text, FDSMagicFormulaParams& Out);
}
