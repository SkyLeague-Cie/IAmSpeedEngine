#pragma once
#include "CoreMinimal.h"
#include <cfloat>

namespace Speed {
/** Friction of one point of a box on a flat face, solved exactly for that point alone.
 * A point that already slides fast keeps the direction of the slip it had before the contact: the friction may stop it
 * along that line, but does not turn with it. A slower point opposes the slip that is left. Between the two the shares
 * change smoothly, so a small change of speed gives a small change of push.
 * Both parts together never exceed the limit, friction times normal impulse.
 */
namespace PlanarFriction {
constexpr double SlowestHit=100.;    // cm/s: a slower hit than this is not counted as slower
struct FPoint
{
	double K00=0,K01=0,K11=0;        // speed given to the point by a unit impulse along the two axes of the face
	double LineU=1,LineT=0;          // direction of the slip before the contact
	double LineK=0,Share=0;          // Share of the limit that acts along that line
	double Line=0,U=0,T=0;           // impulses so far: along the line, then the free part

	void Begin(const double InK00,const double InK01,const double InK11,const double SlipU,const double SlipT,const double Approach)
	{
		K00=InK00;K01=InK01;K11=InK11;
		const double Slip=FMath::Sqrt(SlipU*SlipU+SlipT*SlipT),Half=FMath::Max(Approach,SlowestHit);
		if(Slip>1e-9){LineU=SlipU/Slip;LineT=SlipT/Slip;}
		LineK=K00*LineU*LineU+2*K01*LineU*LineT+K11*LineT*LineT;
		// Half of the friction keeps the first slip when it is as fast as the hit.
		const double A=Slip*Slip*Slip*Slip,B=Half*Half*Half*Half;Share=A/(A+B);
	}
	/** The free part: the least push that stops the point, else the whole limit, opposed to the slip that it leaves.
	 * A and B: speed of the point without this part. */
	void Oppose(const double A,const double B,const double Limit,double& OutU,double& OutT) const
	{
		OutU=OutT=0;
		if(!(Limit>0))return;
		double Mu=0;
		for(int32 Try=0;Try<32;++Try)
		{
			const double D0=K00+Mu,D1=K11+Mu,Det=D0*D1-K01*K01;
			OutU=-(D1*A-K01*B)/Det;OutT=-(D0*B-K01*A)/Det;
			const double Size=FMath::Sqrt(OutU*OutU+OutT*OutT);
			if(Size<=Limit)return;
			// Newton on 1/Size: exact at once for equal axes, and never past the root.
			const double DU=(D1*OutU-K01*OutT)/Det,DT=(D0*OutT-K01*OutU)/Det,Fall=OutU*DU+OutT*DT;
			const double Step=(Size/Limit-1)*Size*Size/Fall;
			if(!(Step>4*DBL_EPSILON*(K00+K11+Mu))||Try==31){OutU*=Limit/Size;OutT*=Limit/Size;return;}
			Mu+=Step;
		}
	}
	/** One turn, from the speed A, B of the point now and its limit now. Returns the change of impulse. */
	void Turn(double A,double B,const double Limit,double& OutU,double& OutT)
	{
		const double LineLimit=Share*Limit,FreeLimit=FMath::Max(0.,Limit-LineLimit);
		const double NextLine=FMath::Clamp(Line-(A*LineU+B*LineT)/LineK,-LineLimit,LineLimit),D=NextLine-Line;
		A+=D*(K00*LineU+K01*LineT);B+=D*(K01*LineU+K11*LineT);
		double NextU,NextT;Oppose(A-K00*U-K01*T,B-K01*U-K11*T,FreeLimit,NextU,NextT);
		OutU=D*LineU+NextU-U;OutT=D*LineT+NextT-T;
		Line=NextLine;U=NextU;T=NextT;
	}
	/** The impulses so far, to compare two turns and to leap ahead of them. */
	FVector State() const { return FVector(Line,U,T); }
	void Set(const FVector& To) { Line=To.X;U=To.Y;T=To.Z; }
	double PushU() const { return Line*LineU+U; }
	double PushT() const { return Line*LineT+T; }
};
}
}
