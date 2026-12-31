#pragma once
#include "CoreMinimal.h"

namespace Speed {
/** Answer of a rigid box to a hard hit on a flat face, all corners together.
 * The hit is a short virtual squeeze: each corner pushes like a damped spring while it is behind the
 * face, and the box turns meanwhile. Only the speeds at the end of the squeeze are used: the box itself has not moved.
 * No corner is chosen, so a small change of attitude gives a small change of speed.
 * Friction follows the slip of each corner. It is whole along Up. Along the other line of the face it grows with the slide of the whole box
 * before the hit: there the box turns left or right for a tiny change of attitude, and a whole friction would follow that choice.
 * A corner that already slides fast when the box arrives, as on a glancing hit or with a high spin, keeps instead the direction of
 * that first slip: the friction may stop it along that line, but does not turn with it. SlipLine sets how fast.
 * Each part of the squeeze is solved implicitly for six speeds: into the face, along its two lines, and the spin.
 * A box that comes at an angle can touch with one corner, leave, then touch with the next one. The squeeze goes on between the two,
 * and its push fades with the time since the first touch: a corner that comes later counts less and less, never yes or no.
 * That later corner is a forecast for a box that turns freely. When the box goes on turning itself, OwnTurn, the push fades sooner.
 */
struct FPlanarSqueezeInput {
 FVector Corners[8];                 // from the centre of mass, at the moment of contact
 FVector N=FVector::UpVector;        // away from the face
 FVector Up=FVector::ZeroVector;     // along the face: the line where friction is whole
 double FaceOffset=0;                // N dot (point of the face - centre of mass)
 FVector V=FVector::ZeroVector,W=FVector::ZeroVector;
 double InvMass=0;
 FMatrix InvI=FMatrix::Identity;     // world frame
 double Bounce=0;                    // speed kept by one corner that hits alone
 double FaceBounce=0;                // speed kept when four corners share the push
 double Friction=0;                  // coefficient along Up
 double Seconds=0;                   // half period of the spring of one corner
 double SlideFade=0;                 // across Up, half of the friction acts when the slide is this share of the speed into the face
 double SlipLine=0;                  // half of the friction keeps the direction of a corner's slip before the hit, when that slip is this many times the speed into the face, 0: none
 double SpinLimit=0;                 // rad/s: the part above it fades with time SpinSeconds, 0: no limit
 double SpinSeconds=0;
 double OwnTurn=0;                   // rad/s that the box can still give itself within NoPushSeconds, 0: only contacts turn it
};
struct FPlanarSqueeze {
 FVector DeltaVelocity=FVector::ZeroVector,DeltaAngularVelocity=FVector::ZeroVector;
 double Seconds=0;                   // from the first touch to the last push
 bool bSolved=false;                 // false: bad input, or no corner came to the face
};
namespace Squeeze {
constexpr double PartSeconds=1./2000.;
constexpr double FullPushSeconds=.03,NoPushSeconds=.2; // after the first touch: the push is whole, then it fades to nothing
constexpr double TurnedNoPushSeconds=.05; // the same end, for a box that has much spin to give itself
constexpr double HalfOwnTurn=20.;    // rad/s: half way between these two ends
constexpr double LittleOwnTurn=10.,MuchOwnTurn=40.; // rad/s: ShareBesideOwnTurn is whole up to the first, nothing from the second
constexpr int32 MaxParts=400;        // NoPushSeconds
constexpr double SlowestHit=100.;    // cm/s: SlideFade and SlipLine never count a slower hit than this
constexpr double SlipSpeed=5.;       // cm/s: friction grows in proportion below about this slip, so it never flips
/** Speed kept by a damped spring that can push but never pull. */
inline double Kept(const double Z){
 if(FMath::Abs(Z-1.)<1e-6)return FMath::Exp(-2.);
 if(Z<1.){const double S=FMath::Sqrt(1.-Z*Z);return FMath::Exp(-Z/S*FMath::Atan2(2.*Z*S,2.*Z*Z-1.));}
 const double S=FMath::Sqrt(Z*Z-1.);return FMath::Exp(-Z/S*FMath::Loge((Z+S)/(Z-S)));
}
/** When the push has faded to nothing. */
inline double PushEnd(const double OwnTurn){
 if(OwnTurn<=0)return NoPushSeconds;
 const double A=OwnTurn/HalfOwnTurn;return TurnedNoPushSeconds+(NoPushSeconds-TurnedNoPushSeconds)/(1.+A*A*A*A);
}
/** The share of this answer when the usual one is wanted while the box still has much spin to give itself: 1 to 0, without a step. */
inline double ShareBesideOwnTurn(const double OwnTurn){
 const double A=FMath::Clamp((OwnTurn-LittleOwnTurn)/(MuchOwnTurn-LittleOwnTurn),0.,1.);return 1.-A*A*(3.-2.*A);
}
inline double Damping(const double Bounce){
 double Lo=0,Hi=50;
 for(int32 I=0;I<60;++I){const double M=.5*(Lo+Hi);if(Kept(M)>Bounce)Lo=M;else Hi=M;}
 return Lo;
}
/** Symmetric positive matrix: no pivot is needed. */
inline bool Solve6(double A[6][6],double B[6]){
 for(int32 C=0;C<6;++C){if(!(A[C][C]>0))return false;for(int32 R=C+1;R<6;++R){const double F=A[R][C]/A[C][C];for(int32 J=C;J<6;++J)A[R][J]-=F*A[C][J];B[R]-=F*B[C];}}
 for(int32 C=5;C>=0;--C){for(int32 J=C+1;J<6;++J)B[C]-=A[C][J]*B[J];B[C]/=A[C][C];}
 for(int32 C=0;C<6;++C)if(!FMath::IsFinite(B[C]))return false;
 return true;
}
}
inline FPlanarSqueeze SolvePlanarSqueeze(const FPlanarSqueezeInput& In)
{
 FPlanarSqueeze Out;
 const auto Finite=[](const double X){return FMath::IsFinite(X);};
 if(!Finite(In.InvMass)||!Finite(In.FaceOffset)||!Finite(In.Seconds)||!Finite(In.Friction)||!Finite(In.SlideFade)||!Finite(In.SlipLine)||!Finite(In.SpinLimit)||!Finite(In.SpinSeconds)||!Finite(In.OwnTurn)||In.OwnTurn<0||
  In.InvMass<=0||In.Seconds<1e-3||In.Friction<0||In.SlideFade<0||In.SlipLine<0||In.SpinLimit<0||(In.SpinLimit>0&&In.SpinSeconds<=0)||
  !(In.Bounce>0&&In.Bounce<1)||!(In.FaceBounce>0&&In.FaceBounce<1)||
  In.V.ContainsNaN()||In.W.ContainsNaN()||In.N.ContainsNaN()||In.Up.ContainsNaN()||FMath::Abs(In.N.SizeSquared()-1.)>1e-9||
  FMath::Abs(In.Up.SizeSquared()-1.)>1e-9||FMath::Abs(FVector::DotProduct(In.N,In.Up))>1e-9)return Out;
 for(const FVector& C:In.Corners)if(C.ContainsNaN())return Out;
 // Per unit of mass, in the frame of the contact pose.
 FMatrix InvI0=FMatrix::Identity;
 for(int32 A=0;A<3;++A)for(int32 B=0;B<3;++B){if(!Finite(In.InvI.M[A][B]))return Out;InvI0.M[A][B]=In.InvI.M[A][B]/In.InvMass;}
 const double Det=InvI0.M[0][0]*(InvI0.M[1][1]*InvI0.M[2][2]-InvI0.M[1][2]*InvI0.M[2][1])-InvI0.M[0][1]*(InvI0.M[1][0]*InvI0.M[2][2]-InvI0.M[1][2]*InvI0.M[2][0])+InvI0.M[0][2]*(InvI0.M[1][0]*InvI0.M[2][1]-InvI0.M[1][1]*InvI0.M[2][0]);
 if(!(Det>0)||!Finite(Det))return Out;
 FMatrix I0=FMatrix::Identity;
 for(int32 A=0;A<3;++A)for(int32 B=0;B<3;++B){const int32 A1=(B+1)%3,A2=(B+2)%3,B1=(A+1)%3,B2=(A+2)%3;I0.M[A][B]=(InvI0.M[A1][B1]*InvI0.M[A2][B2]-InvI0.M[A1][B2]*InvI0.M[A2][B1])/Det;}

 const FVector Into=-In.N,Across=FVector::CrossProduct(In.N,In.Up);
 // Share of the friction across Up: no slope at zero, so a slide that hardly exists changes nothing.
 const double Slide=FVector::DotProduct(In.V,Across),Half=In.SlideFade*FMath::Max(FVector::DotProduct(In.V,Into),Squeeze::SlowestHit);
 // The slip of each corner before the hit: its direction, and the share of the friction that keeps it.
 double LineUp[8],LineAcross[8],LineShare[8];
 for(int32 I=0;I<8;++I)
 {
  const FVector U=In.V+FVector::CrossProduct(In.W,In.Corners[I]);
  const double SlipUp=FVector::DotProduct(U,In.Up),SlipAcross=FVector::DotProduct(U,Across),Slip=FMath::Sqrt(SlipUp*SlipUp+SlipAcross*SlipAcross);
  const double HalfSlip=In.SlipLine*FMath::Max(FVector::DotProduct(U,Into),Squeeze::SlowestHit);
  LineUp[I]=Slip>1e-9?SlipUp/Slip:1.;LineAcross[I]=Slip>1e-9?SlipAcross/Slip:0.;
  // Fourth power: a nearly frontal hit, whose corners slide at a third of its speed into the face, keeps less than one percent of it.
  const double A=Slip*Slip*Slip*Slip,B=HalfSlip*HalfSlip*HalfSlip*HalfSlip;
  LineShare[I]=B>0?A/(A+B):0.;
 }
 const double AcrossShare=Half>0?Slide*Slide/(Slide*Slide+Half*Half):1.;
 const double Z1=Squeeze::Damping(In.Bounce),Z2=Squeeze::Damping(In.FaceBounce),Rate=UE_DOUBLE_PI/In.Seconds;
 constexpr double H=Squeeze::PartSeconds;
 const double End=Squeeze::PushEnd(In.OwnTurn);
 const double Fade=In.SpinLimit>0?FMath::Exp(-H/In.SpinSeconds):1.;

 FVector V=In.V,W=In.W;FQuat Q=FQuat::Identity;double Moved=0;bool bTouched=false;
 for(int32 Part=0;Part<Squeeze::MaxParts;++Part)
 {
  if((Part+.5)*H>=End)break; // the push of a part is the one at its middle
  const double Late=FMath::Clamp(((Part+.5)*H-Squeeze::FullPushSeconds)/(End-Squeeze::FullPushSeconds),0.,1.),Push=1.-Late*Late*(3.-2.*Late);
  struct FRow{double J[6],G[2][6],T[6],C,F0,F;int32 Corner;};
  FRow Rows[8];double Depth[8];int32 Count=0;double Total=0,Deepest=0;FVector Arms[8];
  for(int32 Corner=0;Corner<8;++Corner){const FVector R=Q.RotateVector(In.Corners[Corner]);const double P=Moved+FVector::DotProduct(R,Into)+In.FaceOffset;if(P>0){Rows[Count].Corner=Corner;Arms[Count]=R;Depth[Count++]=P;Total+=P;Deepest=FMath::Max(Deepest,P);}}
  if(Count>0)
  {
   bTouched=true;Out.Seconds=(Part+1)*H;
   const double Z=Z1+(Z2-Z1)*FMath::Min(1.,(1.-Deepest/Total)/.75);
   const FVector WL=Q.UnrotateVector(W),Momentum=Q.RotateVector(FVector(I0.TransformVector(WL)));
   const double U0[6]={FVector::DotProduct(V,Into),FVector::DotProduct(V,In.Up),FVector::DotProduct(V,Across),W.X,W.Y,W.Z};
   const auto Dot6=[](const double A[6],const double B[6]){return A[0]*B[0]+A[1]*B[1]+A[2]*B[2]+A[3]*B[3]+A[4]*B[4]+A[5]*B[5];};
   bool bActive[8];
   for(int32 I=0;I<Count;++I)
   {
    FRow& R=Rows[I];const FVector JW=FVector::CrossProduct(Arms[I],Into),L=Q.UnrotateVector(JW);
    const auto Line=[&](double Out6[6],const int32 Axis,const FVector& Turn){for(int32 K=0;K<3;++K){Out6[K]=K==Axis?1.:0.;Out6[3+K]=Turn[K];}};
    Line(R.J,0,JW);Line(R.G[0],1,FVector::CrossProduct(Arms[I],In.Up));Line(R.G[1],2,FVector::CrossProduct(Arms[I],Across));
    for(int32 K=0;K<6;++K)R.T[K]=LineUp[R.Corner]*R.G[0][K]+LineAcross[R.Corner]*R.G[1][K];
    const double M=Push/(1.+FVector::DotProduct(L,FVector(InvI0.TransformVector(L))));
    R.C=M*(2.*Z*Rate+H*Rate*Rate);R.F0=M*Rate*Rate*Depth[I];R.F=FMath::Max(0.,R.F0+2.*M*Z*Rate*Dot6(R.J,U0));bActive[I]=true;
   }
   double Inertia[3][3];
   {const FVector Axis[3]={Q.RotateVector(FVector(1,0,0)),Q.RotateVector(FVector(0,1,0)),Q.RotateVector(FVector(0,0,1))};
    for(int32 A=0;A<3;++A)for(int32 B=0;B<3;++B){double S=0;for(int32 K=0;K<3;++K)for(int32 L=0;L<3;++L)S+=Axis[K][A]*I0.M[K][L]*Axis[L][B];Inertia[A][B]=S;}}
   double X[6];
   // A corner that would pull is left out, then the part is solved again.
   for(int32 Turn=0;Turn<4;++Turn)
   {
    double A[6][6]={};for(int32 K=0;K<3;++K){X[K]=U0[K];X[3+K]=Momentum[K];A[K][K]=1;for(int32 L=0;L<3;++L)A[3+K][3+L]=Inertia[K][L];}
    for(int32 I=0;I<Count;++I)if(bActive[I])
    {
     // Two coefficients: Friction along Up, AcrossShare times that across it. The push of friction stays within that ellipse.
     // The rest acts along the slip of this corner before the hit.
     const FRow& R=Rows[I];const double SlipUp=Dot6(R.G[0],U0),SlipAcross=AcrossShare*Dot6(R.G[1],U0),SlipLine=Dot6(R.T,U0),OnLine=LineShare[R.Corner];
     const double DragLine=OnLine*In.Friction*R.F/FMath::Sqrt(SlipLine*SlipLine+Squeeze::SlipSpeed*Squeeze::SlipSpeed);
     const double Drag=(1.-OnLine)*In.Friction*R.F/FMath::Sqrt(SlipUp*SlipUp+SlipAcross*SlipAcross+Squeeze::SlipSpeed*Squeeze::SlipSpeed),DragAcross=Drag*AcrossShare*AcrossShare;
     for(int32 K=0;K<6;++K){X[K]-=H*R.F0*R.J[K];for(int32 L=0;L<6;++L)A[K][L]+=H*(R.C*R.J[K]*R.J[L]+Drag*R.G[0][K]*R.G[0][L]+DragAcross*R.G[1][K]*R.G[1][L]+DragLine*R.T[K]*R.T[L]);}
    }
    if(!Squeeze::Solve6(A,X))return Out;
    bool bPulls=false;
    for(int32 I=0;I<Count;++I)if(bActive[I]){const double F=Rows[I].F0+Rows[I].C*Dot6(Rows[I].J,X);Rows[I].F=FMath::Max(0.,F);if(F<0){bActive[I]=false;bPulls=true;}}
    if(Turn>=1&&!bPulls)break;
   }
   V+=(X[0]-U0[0])*Into+(X[1]-U0[1])*In.Up+(X[2]-U0[2])*Across;W=FVector(X[3],X[4],X[5]);
  }
  double Spin=W.Size();
  if(bTouched&&In.SpinLimit>0&&Spin>In.SpinLimit){const double Kept=(In.SpinLimit+(Spin-In.SpinLimit)*Fade)/Spin;W*=Kept;Spin*=Kept;}
  if(Spin>1e-9){const double Angle=.5*Spin*H,K=FMath::Sin(Angle)/Spin;Q=FQuat(W.X*K,W.Y*K,W.Z*K,FMath::Cos(Angle))*Q;Q.Normalize();}
  Moved+=FVector::DotProduct(V,Into)*H;
 }
 if(bTouched&&!V.ContainsNaN()&&!W.ContainsNaN()){Out.DeltaVelocity=V-In.V;Out.DeltaAngularVelocity=W-In.W;Out.bSolved=true;}
 return Out;
}
}
