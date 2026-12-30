#pragma once
#include "CoreMinimal.h"

namespace Speed {
/** Answer of a rigid box to a hard hit on a flat face, all corners together.
 * The hit is a short virtual squeeze: each corner pushes like a damped spring while it is behind the
 * face, and the box turns meanwhile. Only the speeds at the end of the squeeze are used: the box itself has not moved.
 * No corner is chosen, so a small change of attitude gives a small change of speed.
 * Each part of the squeeze is solved implicitly for five speeds: into the face, along the slide, and the spin.
 * A box that comes at an angle can touch with one corner, leave, then touch with the next one. The squeeze goes on between the two,
 * and its push fades with the time since the first touch: a corner that comes later counts less and less, never yes or no.
 */
struct FPlanarSqueezeInput {
 FVector Corners[8];                 // from the centre of mass, at the moment of contact
 FVector N=FVector::UpVector;        // away from the face
 double FaceOffset=0;                // N dot (point of the face - centre of mass)
 FVector V=FVector::ZeroVector,W=FVector::ZeroVector;
 double InvMass=0;
 FMatrix InvI=FMatrix::Identity;     // world frame
 double Bounce=0;                    // speed kept by one corner that hits alone
 double FaceBounce=0;                // speed kept when four corners share the push
 double Friction=0;                  // along the slide of the whole box before the hit
 double Seconds=0;                   // half period of the spring of one corner
 double SlideFade=0;                 // cm/s: a slide slower than this has a weaker friction, its direction means little
 double SpinLimit=0;                 // rad/s: the part above it fades with time SpinSeconds, 0: no limit
 double SpinSeconds=0;
};
struct FPlanarSqueeze {
 FVector DeltaVelocity=FVector::ZeroVector,DeltaAngularVelocity=FVector::ZeroVector;
 double Seconds=0;                   // from the first touch to the last push
 bool bSolved=false;                 // false: bad input, or no corner came to the face
};
namespace Squeeze {
constexpr double PartSeconds=1./2000.;
constexpr double FullPushSeconds=.03,NoPushSeconds=.09; // after the first touch: the push is whole, then it fades to nothing
constexpr int32 MaxParts=180;        // NoPushSeconds
constexpr double SlipSpeed=5.;       // cm/s: friction grows in proportion below about this slip, so it never flips
/** Speed kept by a damped spring that can push but never pull. */
inline double Kept(const double Z){
 if(FMath::Abs(Z-1.)<1e-6)return FMath::Exp(-2.);
 if(Z<1.){const double S=FMath::Sqrt(1.-Z*Z);return FMath::Exp(-Z/S*FMath::Atan2(2.*Z*S,2.*Z*Z-1.));}
 const double S=FMath::Sqrt(Z*Z-1.);return FMath::Exp(-Z/S*FMath::Loge((Z+S)/(Z-S)));
}
inline double Damping(const double Bounce){
 double Lo=0,Hi=50;
 for(int32 I=0;I<60;++I){const double M=.5*(Lo+Hi);if(Kept(M)>Bounce)Lo=M;else Hi=M;}
 return Lo;
}
/** Symmetric positive matrix: no pivot is needed. */
inline bool Solve5(double A[5][5],double B[5]){
 for(int32 C=0;C<5;++C){if(!(A[C][C]>0))return false;for(int32 R=C+1;R<5;++R){const double F=A[R][C]/A[C][C];for(int32 J=C;J<5;++J)A[R][J]-=F*A[C][J];B[R]-=F*B[C];}}
 for(int32 C=4;C>=0;--C){for(int32 J=C+1;J<5;++J)B[C]-=A[C][J]*B[J];B[C]/=A[C][C];}
 for(int32 C=0;C<5;++C)if(!FMath::IsFinite(B[C]))return false;
 return true;
}
}
inline FPlanarSqueeze SolvePlanarSqueeze(const FPlanarSqueezeInput& In)
{
 FPlanarSqueeze Out;
 const auto Finite=[](const double X){return FMath::IsFinite(X);};
 if(!Finite(In.InvMass)||!Finite(In.FaceOffset)||!Finite(In.Seconds)||!Finite(In.Friction)||!Finite(In.SlideFade)||!Finite(In.SpinLimit)||!Finite(In.SpinSeconds)||
  In.InvMass<=0||In.Seconds<1e-3||In.Friction<0||In.SlideFade<0||In.SpinLimit<0||(In.SpinLimit>0&&In.SpinSeconds<=0)||
  !(In.Bounce>0&&In.Bounce<1)||!(In.FaceBounce>0&&In.FaceBounce<1)||
  In.V.ContainsNaN()||In.W.ContainsNaN()||In.N.ContainsNaN()||FMath::Abs(In.N.SizeSquared()-1.)>1e-9)return Out;
 for(const FVector& C:In.Corners)if(C.ContainsNaN())return Out;
 // Per unit of mass, in the frame of the contact pose.
 FMatrix InvI0=FMatrix::Identity;
 for(int32 A=0;A<3;++A)for(int32 B=0;B<3;++B){if(!Finite(In.InvI.M[A][B]))return Out;InvI0.M[A][B]=In.InvI.M[A][B]/In.InvMass;}
 const double Det=InvI0.M[0][0]*(InvI0.M[1][1]*InvI0.M[2][2]-InvI0.M[1][2]*InvI0.M[2][1])-InvI0.M[0][1]*(InvI0.M[1][0]*InvI0.M[2][2]-InvI0.M[1][2]*InvI0.M[2][0])+InvI0.M[0][2]*(InvI0.M[1][0]*InvI0.M[2][1]-InvI0.M[1][1]*InvI0.M[2][0]);
 if(!(Det>0)||!Finite(Det))return Out;
 FMatrix I0=FMatrix::Identity;
 for(int32 A=0;A<3;++A)for(int32 B=0;B<3;++B){const int32 A1=(B+1)%3,A2=(B+2)%3,B1=(A+1)%3,B2=(A+2)%3;I0.M[A][B]=(InvI0.M[A1][B1]*InvI0.M[A2][B2]-InvI0.M[A1][B2]*InvI0.M[A2][B1])/Det;}

 const FVector Into=-In.N,Slide=In.V-FVector::DotProduct(In.V,In.N)*In.N;
 const double SlideSpeed=Slide.Size();
 FVector D,Unused;
 if(SlideSpeed>1e-12)D=Slide/SlideSpeed;else In.N.FindBestAxisVectors(D,Unused);
 const double SlideShare=SlideSpeed>1e-12?SlideSpeed/FMath::Sqrt(SlideSpeed*SlideSpeed+In.SlideFade*In.SlideFade):0.;
 const double Z1=Squeeze::Damping(In.Bounce),Z2=Squeeze::Damping(In.FaceBounce),Rate=UE_DOUBLE_PI/In.Seconds;
 constexpr double H=Squeeze::PartSeconds;
 const double Fade=In.SpinLimit>0?FMath::Exp(-H/In.SpinSeconds):1.;

 FVector V=In.V,W=In.W;FQuat Q=FQuat::Identity;double Moved=0;bool bTouched=false;
 for(int32 Part=0;Part<Squeeze::MaxParts;++Part)
 {
  const double Late=FMath::Clamp(((Part+.5)*H-Squeeze::FullPushSeconds)/(Squeeze::NoPushSeconds-Squeeze::FullPushSeconds),0.,1.),Push=1.-Late*Late*(3.-2.*Late);
  struct FRow{double J[5],G[5],C,F0,F;};
  FRow Rows[8];double Depth[8];int32 Count=0;double Total=0,Deepest=0;FVector Arms[8];
  for(const FVector& Corner:In.Corners){const FVector R=Q.RotateVector(Corner);const double P=Moved+FVector::DotProduct(R,Into)+In.FaceOffset;if(P>0){Arms[Count]=R;Depth[Count++]=P;Total+=P;Deepest=FMath::Max(Deepest,P);}}
  if(Count>0)
  {
   bTouched=true;Out.Seconds=(Part+1)*H;
   const double Z=Z1+(Z2-Z1)*FMath::Min(1.,(1.-Deepest/Total)/.75);
   const FVector WL=Q.UnrotateVector(W),Momentum=Q.RotateVector(FVector(I0.TransformVector(WL)));
   const double U0[5]={FVector::DotProduct(V,Into),FVector::DotProduct(V,D),W.X,W.Y,W.Z};
   const auto Dot5=[](const double A[5],const double B[5]){return A[0]*B[0]+A[1]*B[1]+A[2]*B[2]+A[3]*B[3]+A[4]*B[4];};
   bool bActive[8];
   for(int32 I=0;I<Count;++I)
   {
    FRow& R=Rows[I];const FVector JW=FVector::CrossProduct(Arms[I],Into),GW=FVector::CrossProduct(Arms[I],D),L=Q.UnrotateVector(JW);
    R.J[0]=1;R.J[1]=0;R.G[0]=0;R.G[1]=1;for(int32 K=0;K<3;++K){R.J[2+K]=JW[K];R.G[2+K]=GW[K];}
    const double M=Push/(1.+FVector::DotProduct(L,FVector(InvI0.TransformVector(L))));
    R.C=M*(2.*Z*Rate+H*Rate*Rate);R.F0=M*Rate*Rate*Depth[I];R.F=FMath::Max(0.,R.F0+2.*M*Z*Rate*Dot5(R.J,U0));bActive[I]=true;
   }
   double Inertia[3][3];
   {const FVector Axis[3]={Q.RotateVector(FVector(1,0,0)),Q.RotateVector(FVector(0,1,0)),Q.RotateVector(FVector(0,0,1))};
    for(int32 A=0;A<3;++A)for(int32 B=0;B<3;++B){double S=0;for(int32 K=0;K<3;++K)for(int32 L=0;L<3;++L)S+=Axis[K][A]*I0.M[K][L]*Axis[L][B];Inertia[A][B]=S;}}
   double X[5];
   // A corner that would pull is left out, then the part is solved again.
   for(int32 Turn=0;Turn<4;++Turn)
   {
    double A[5][5]={};X[0]=U0[0];X[1]=U0[1];for(int32 K=0;K<3;++K)X[2+K]=Momentum[K];
    A[0][0]=A[1][1]=1;for(int32 K=0;K<3;++K)for(int32 L=0;L<3;++L)A[2+K][2+L]=Inertia[K][L];
    for(int32 I=0;I<Count;++I)if(bActive[I])
    {
     const FRow& R=Rows[I];const double Slip=Dot5(R.G,U0),Drag=In.Friction*SlideShare*R.F/FMath::Sqrt(Slip*Slip+Squeeze::SlipSpeed*Squeeze::SlipSpeed);
     for(int32 K=0;K<5;++K){X[K]-=H*R.F0*R.J[K];for(int32 L=0;L<5;++L)A[K][L]+=H*(R.C*R.J[K]*R.J[L]+Drag*R.G[K]*R.G[L]);}
    }
    if(!Squeeze::Solve5(A,X))return Out;
    bool bPulls=false;
    for(int32 I=0;I<Count;++I)if(bActive[I]){const double F=Rows[I].F0+Rows[I].C*Dot5(Rows[I].J,X);Rows[I].F=FMath::Max(0.,F);if(F<0){bActive[I]=false;bPulls=true;}}
    if(Turn>=1&&!bPulls)break;
   }
   V+=(X[0]-U0[0])*Into+(X[1]-U0[1])*D;W=FVector(X[2],X[3],X[4]);
  }
  double Spin=W.Size();
  if(bTouched&&In.SpinLimit>0&&Spin>In.SpinLimit){const double Kept=(In.SpinLimit+(Spin-In.SpinLimit)*Fade)/Spin;W*=Kept;Spin*=Kept;}
  if(Spin>1e-9){const double Half=.5*Spin*H,K=FMath::Sin(Half)/Spin;Q=FQuat(W.X*K,W.Y*K,W.Z*K,FMath::Cos(Half))*Q;Q.Normalize();}
  Moved+=FVector::DotProduct(V,Into)*H;
 }
 if(bTouched&&!V.ContainsNaN()&&!W.ContainsNaN()){Out.DeltaVelocity=V-In.V;Out.DeltaAngularVelocity=W-In.W;Out.bSolved=true;}
 return Out;
}
}
