#pragma once

// The traction control's settings (Aids/DSTCS.h), apart so the vehicle params can hold them.

namespace DS
{
	struct FDSTCSParams
	{
		double TargetSlip = 0.10;      // On: the driven tyres held near their peak (kappa ~0.09)
		double SportSlip = 0.18;       // Sport: more, for a sliding exit
		double SlipSpeedFloor = 5.0;   // m/s: slip is taken against at least this, so pulling away is not all slip
		double CutGain = 12.0;         // per second, per unit of slip over (or under) the target: the cap's change
		double RecoverRate = 4.0;      // per second: the most it gives back
		double CutProportional = 2.0;  // per unit of slip over the target: the cut at once
		double MinLimit = 0.15;
		// Brake intervention (EDL): a driven wheel spinning past its partner is braked, sending torque across an
		// open differential to the one that grips.
		double EDLSlip = 0.12;         // the spinning wheel's lead over its partner before it is braked
		double EDLGain = 600e5;        // Pa per unit of lead over that
		double EDLMaxPressure = 100e5; // Pa: the pump's relief valve
		double EDLMaxSpeed = 40.0 / 3.6; // m/s: above this, only the engine cut
	};
}
