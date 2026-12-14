#pragma once

// The ABS's settings (Aids/DSABS.h), apart so the vehicle params can hold them.

namespace DS
{
	struct FDSABSParams
	{
		double TargetSlip = 0.10;      // where a dry tyre's braking force peaks, a little past it
		double DumpSlip = 0.15;        // beyond this the wheel is locking: dump
		double DecelThreshold = 14.0;  // m/s^2 of wheel deceleration (past what the car can do) that dumps early...
		double DecelSlip = 0.05;       // ...once the wheel slips this much
		double ReapplySlip = 0.06;     // the wheel back under this: reapply
		double ReapplyShare = 0.8;     // of the pressure the wheel locked at, at once
		double ReapplyRate = 250e5;    // Pa/s: then the stepped build, on dry asphalt (scaled by the friction estimate)
		double MinReapplyRate = 60e5;  // on ice
		double MinSpeed = 2.0;         // m/s: below this the wheels may lock (the car is stopping)
		double MinPedal = 0.02;
	};
}
