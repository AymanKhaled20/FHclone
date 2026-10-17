#include "Sim/Tyre/DSTyreParams.h"

#include <cstdlib>
#include <cstring>

namespace DS
{
	namespace
	{
		struct FField
		{
			const char* Name;
			double FDSMagicFormulaParams::* Member;
		};

#define DS_TIR_FIELD(Name) { #Name, &FDSMagicFormulaParams::Name }
		const FField Fields[] = {
			DS_TIR_FIELD(UNLOADED_RADIUS), DS_TIR_FIELD(WIDTH), DS_TIR_FIELD(ASPECT_RATIO), DS_TIR_FIELD(RIM_RADIUS), DS_TIR_FIELD(NOMPRES), DS_TIR_FIELD(INFLPRES),
			DS_TIR_FIELD(FNOMIN), DS_TIR_FIELD(LONGVL), DS_TIR_FIELD(VXLOW),
			DS_TIR_FIELD(FZMIN), DS_TIR_FIELD(FZMAX), DS_TIR_FIELD(KPUMIN), DS_TIR_FIELD(KPUMAX), DS_TIR_FIELD(ALPMIN),
			DS_TIR_FIELD(ALPMAX), DS_TIR_FIELD(CAMMIN), DS_TIR_FIELD(CAMMAX), DS_TIR_FIELD(PRESMIN), DS_TIR_FIELD(PRESMAX),
			DS_TIR_FIELD(LFZO), DS_TIR_FIELD(LCX), DS_TIR_FIELD(LMUX), DS_TIR_FIELD(LEX), DS_TIR_FIELD(LKX),
			DS_TIR_FIELD(LHX), DS_TIR_FIELD(LVX), DS_TIR_FIELD(LCY), DS_TIR_FIELD(LMUY), DS_TIR_FIELD(LEY),
			DS_TIR_FIELD(LKY), DS_TIR_FIELD(LKYC), DS_TIR_FIELD(LHY), DS_TIR_FIELD(LVY), DS_TIR_FIELD(LTR),
			DS_TIR_FIELD(LRES), DS_TIR_FIELD(LXAL), DS_TIR_FIELD(LYKA), DS_TIR_FIELD(LVYKA), DS_TIR_FIELD(LS),
			DS_TIR_FIELD(LMY), DS_TIR_FIELD(LKZC), DS_TIR_FIELD(LMUV),
			DS_TIR_FIELD(PCX1), DS_TIR_FIELD(PDX1), DS_TIR_FIELD(PDX2), DS_TIR_FIELD(PDX3),
			DS_TIR_FIELD(PEX1), DS_TIR_FIELD(PEX2), DS_TIR_FIELD(PEX3), DS_TIR_FIELD(PEX4),
			DS_TIR_FIELD(PKX1), DS_TIR_FIELD(PKX2), DS_TIR_FIELD(PKX3), DS_TIR_FIELD(PHX1), DS_TIR_FIELD(PHX2),
			DS_TIR_FIELD(PVX1), DS_TIR_FIELD(PVX2), DS_TIR_FIELD(PPX1), DS_TIR_FIELD(PPX2), DS_TIR_FIELD(PPX3),
			DS_TIR_FIELD(PPX4), DS_TIR_FIELD(RBX1), DS_TIR_FIELD(RBX2), DS_TIR_FIELD(RBX3), DS_TIR_FIELD(RCX1),
			DS_TIR_FIELD(REX1), DS_TIR_FIELD(REX2), DS_TIR_FIELD(RHX1),
			DS_TIR_FIELD(QSY1), DS_TIR_FIELD(QSY2), DS_TIR_FIELD(QSY3), DS_TIR_FIELD(QSY4), DS_TIR_FIELD(QSY5),
			DS_TIR_FIELD(QSY6), DS_TIR_FIELD(QSY7), DS_TIR_FIELD(QSY8),
			DS_TIR_FIELD(PCY1), DS_TIR_FIELD(PDY1), DS_TIR_FIELD(PDY2), DS_TIR_FIELD(PDY3),
			DS_TIR_FIELD(PEY1), DS_TIR_FIELD(PEY2), DS_TIR_FIELD(PEY3), DS_TIR_FIELD(PEY4), DS_TIR_FIELD(PEY5),
			DS_TIR_FIELD(PKY1), DS_TIR_FIELD(PKY2), DS_TIR_FIELD(PKY3), DS_TIR_FIELD(PKY4), DS_TIR_FIELD(PKY5),
			DS_TIR_FIELD(PKY6), DS_TIR_FIELD(PKY7), DS_TIR_FIELD(PHY1), DS_TIR_FIELD(PHY2),
			DS_TIR_FIELD(PVY1), DS_TIR_FIELD(PVY2), DS_TIR_FIELD(PVY3), DS_TIR_FIELD(PVY4),
			DS_TIR_FIELD(PPY1), DS_TIR_FIELD(PPY2), DS_TIR_FIELD(PPY3), DS_TIR_FIELD(PPY4), DS_TIR_FIELD(PPY5),
			DS_TIR_FIELD(RBY1), DS_TIR_FIELD(RBY2), DS_TIR_FIELD(RBY3), DS_TIR_FIELD(RBY4), DS_TIR_FIELD(RCY1),
			DS_TIR_FIELD(REY1), DS_TIR_FIELD(REY2), DS_TIR_FIELD(RHY1), DS_TIR_FIELD(RHY2),
			DS_TIR_FIELD(RVY1), DS_TIR_FIELD(RVY2), DS_TIR_FIELD(RVY3), DS_TIR_FIELD(RVY4), DS_TIR_FIELD(RVY5),
			DS_TIR_FIELD(RVY6),
			DS_TIR_FIELD(QBZ1), DS_TIR_FIELD(QBZ2), DS_TIR_FIELD(QBZ3), DS_TIR_FIELD(QBZ4), DS_TIR_FIELD(QBZ5),
			DS_TIR_FIELD(QBZ9), DS_TIR_FIELD(QBZ10), DS_TIR_FIELD(QCZ1),
			DS_TIR_FIELD(QDZ1), DS_TIR_FIELD(QDZ2), DS_TIR_FIELD(QDZ3), DS_TIR_FIELD(QDZ4), DS_TIR_FIELD(QDZ6),
			DS_TIR_FIELD(QDZ7), DS_TIR_FIELD(QDZ8), DS_TIR_FIELD(QDZ9), DS_TIR_FIELD(QDZ10), DS_TIR_FIELD(QDZ11),
			DS_TIR_FIELD(QEZ1), DS_TIR_FIELD(QEZ2), DS_TIR_FIELD(QEZ3), DS_TIR_FIELD(QEZ4), DS_TIR_FIELD(QEZ5),
			DS_TIR_FIELD(QHZ1), DS_TIR_FIELD(QHZ2), DS_TIR_FIELD(QHZ3), DS_TIR_FIELD(QHZ4),
			DS_TIR_FIELD(PPZ1), DS_TIR_FIELD(PPZ2), DS_TIR_FIELD(SSZ1), DS_TIR_FIELD(SSZ2), DS_TIR_FIELD(SSZ3),
			DS_TIR_FIELD(SSZ4),
			DS_TIR_FIELD(LONGITUDINAL_STIFFNESS), DS_TIR_FIELD(LATERAL_STIFFNESS),
			DS_TIR_FIELD(PCFX1), DS_TIR_FIELD(PCFX2), DS_TIR_FIELD(PCFX3), DS_TIR_FIELD(PCFY1), DS_TIR_FIELD(PCFY2), DS_TIR_FIELD(PCFY3),
			DS_TIR_FIELD(PFZ1),
		};
#undef DS_TIR_FIELD

		const char* const Required[] = { "UNLOADED_RADIUS", "WIDTH", "NOMPRES", "FNOMIN" };

		std::string_view Trim(std::string_view S)
		{
			const char* Ws = " \t\r\n";
			const size_t B = S.find_first_not_of(Ws);
			if (B == std::string_view::npos) { return {}; }
			const size_t E = S.find_last_not_of(Ws);
			return S.substr(B, E - B + 1);
		}

		bool ParseNumber(std::string_view S, double& Out)
		{
			const std::string Copy(S);
			char* End = nullptr;
			Out = std::strtod(Copy.c_str(), &End);
			return End != Copy.c_str() && *End == '\0';
		}
	}

	FDSTirParseResult ParseTir(std::string_view Text, FDSMagicFormulaParams& Out)
	{
		FDSTirParseResult R;
		bool bSeenRequired[sizeof(Required) / sizeof(Required[0])] = {};
		int LineNo = 0;
		size_t Pos = 0;
		while (Pos <= Text.size())
		{
			const size_t Eol = Text.find('\n', Pos);
			std::string_view Line = Text.substr(Pos, Eol == std::string_view::npos ? std::string_view::npos : Eol - Pos);
			Pos = Eol == std::string_view::npos ? Text.size() + 1 : Eol + 1;
			++LineNo;

			if (const size_t Comment = Line.find('$'); Comment != std::string_view::npos) { Line = Line.substr(0, Comment); }
			Line = Trim(Line);
			if (Line.empty() || Line[0] == '!' || Line[0] == '[') { continue; }

			const size_t Eq = Line.find('=');
			if (Eq == std::string_view::npos) { continue; } // free text such as the [SHAPE] table header
			const std::string_view Key = Trim(Line.substr(0, Eq));
			const std::string_view Value = Trim(Line.substr(Eq + 1));
			if (Value.empty() || Value[0] == '\'') { continue; }

			if (Key == "FITTYP")
			{
				double Fit = 0.0;
				if (!ParseNumber(Value, Fit) || (Fit != 61.0 && Fit != 62.0))
				{
					R.Error = "line " + std::to_string(LineNo) + ": FITTYP " + std::string(Value) + " is not MF 6.1/6.2";
					return R;
				}
				continue;
			}

			for (const FField& F : Fields)
			{
				if (Key != F.Name) { continue; }
				double V = 0.0;
				if (!ParseNumber(Value, V))
				{
					R.Error = "line " + std::to_string(LineNo) + ": " + std::string(Key) + " has a bad value '" + std::string(Value) + "'";
					return R;
				}
				Out.*F.Member = V;
				++R.NumValues;
				for (size_t i = 0; i < sizeof(Required) / sizeof(Required[0]); ++i)
				{
					if (Key == Required[i]) { bSeenRequired[i] = true; }
				}
				break;
			}
		}

		for (size_t i = 0; i < sizeof(Required) / sizeof(Required[0]); ++i)
		{
			if (!bSeenRequired[i])
			{
				R.Error = std::string("missing ") + Required[i];
				return R;
			}
		}
		R.bOk = true;
		return R;
	}
}
