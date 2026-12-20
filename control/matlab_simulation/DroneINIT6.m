%% UAV
% --------------------------------------------
% Plant-> Full UAV MODEL: Based on the M600 with 4 propellers
% --------------------------------------------
% Number of Propellers 
% Rotation Direction
%UAV.vsi=[1 -1 1 -1];
UAV.vsi=[1 -1 1 -1 1 -1];

UAV.nr=length(UAV.vsi);
% Propeller half-length
UAV.BladeR=27/100;%
% Motor Center ArmAltitude (ArmAlt -> h)
% Motor Center Horizontal Displacement (d)
UAV.h=0*4.5/100;%m
UAV.d=57/100;%m
UAV.ArmAlt=UAV.h; 
UAV.ArmLength=sqrt(UAV.d^2+UAV.h^2);
% UAV's mass with payload
UAV.m=10.5;%kg
% Maximum Thrust
%UAV.fimax=30*10/6;
% Nominal Spin Rotation
UAV.dtinom=1000*2*pi/60; %rd/s
% Nominal Thrust Magnitude
UAV.finom=1.5*UAV.m*par.g/6; %N
% Nominal Armature Current and Voltage Magnitude
%UAV.ianom=4; %A
%UAV.MotorDriveVnom=24;%V
% Structure Inertia Matrix 
% Assumed to be a sphere in the center with radius rsphere and mass msphere
% plus 4 (or 6) point mass mrotor ArmLength = sqrt(d^2+h^2) appart
UAV.rsphere=UAV.ArmLength/4;
UAV.msphere=UAV.m*70/100;
UAV.mrotor=(UAV.m*30/100)/6;
% Propeller Hub Inertia Matrix and Mass
% assume a cylinder with radius rcyl and length 2*BladeR and mass mi
UAV.rcyl=1/100;
% Propeller-Hub mass 
UAV.mi=UAV.mrotor*20/100;%kg
% Propeller Hub (Motor)
%Bi
%UAV.Bi=1e-6;
%kwi
%UAV.kwi=UAV.MotorDriveVnom/UAV.dtinom;
%ki
%UAV.kii=UAV.kwi;
%rai
%UAV.rai=7;
%Lai
%UAV.Lai=1e-1;
%=================================================
% Parameters Calculated
%=================================================
% ---------------------------------------------------------
% Geometry and Rotation Matrices
% ---------------------------------------------------------
% Rotation Matrix Rbi, Position Vector pbi
UAV.pbi{1}=[UAV.d*cos(0);UAV.d*sin(0);UAV.ArmAlt]; 
alpha=atan(UAV.pbi{1}(3)/UAV.pbi{1}(1));
ROTYArmEle=[cos(-alpha) 0 sin(-alpha);0 1 0;-sin(-alpha) 0  cos(-alpha)];

Rbibar{1}=ROTYArmEle;
ROTZarm=[cos(0) -sin(0) 0;sin(0) cos(0) 0;0 0 1];
   
%theta=0*[pi/3;pi/4;pi/6;pi/2];
theta=0*[pi/3;pi/4;pi/6;pi/2;pi/6;pi/4];

ROTZTI=[cos(theta(1)) -sin(theta(1)) 0;sin(theta(1)) cos(theta(1)) 0;0 0 1];
UAV.Rbi{1}=Rbibar{1}*ROTZTI;
  
for j=2:UAV.nr
    PIsym=pi;
    ArmAngle=(j-1)*(2*PIsym/UAV.nr);
    UAV.pbi{j}=[UAV.d*cos(ArmAngle);UAV.d*sin(ArmAngle);UAV.ArmAlt]; 
    
    ROTZarm=[cos((2*PIsym/UAV.nr)) -sin((2*PIsym/UAV.nr)) 0;sin((2*PIsym/UAV.nr)) cos((2*PIsym/UAV.nr)) 0;0 0 1];
    Rbibar{j}=ROTZarm*Rbibar{j-1};
    
    ROTZTI=[cos(theta(j)) -sin(theta(j)) 0;sin(theta(j)) cos(theta(j)) 0;0 0 1];
    UAV.Rbi{j}=Rbibar{j}*ROTZTI;
end
% ---------------------------------------------------------
% Inertial Matrices
% ---------------------------------------------------------
% Structure Inertia Matrix 
% Assumed to be a sphere in the center with radius rsphere and mass msphere
% plus 4 (or 6) point mass mrotor ArmLength appart
UAV.Ibx=(2/5)*UAV.msphere*UAV.rsphere^2+2*UAV.mrotor*UAV.ArmLength^2;
UAV.Iby=(2/5)*UAV.msphere*UAV.rsphere^2+2*UAV.mrotor*UAV.ArmLength^2;
UAV.Ibz=(2/5)*UAV.msphere*UAV.rsphere^2+4*UAV.mrotor*UAV.ArmLength^2;
UAV.Ib=diag([UAV.Ibx UAV.Iby UAV.Ibz]);%kg m2
%UAV.Ib=diag([0.034 0.034 0.097]);%kg m2
% Propeller Hub Inertia Matrix
UAV.Ix=UAV.mi*UAV.rcyl^2/4+UAV.mi*(2*UAV.BladeR)^2/3;
UAV.Iy=UAV.mi*UAV.rcyl^2/4+UAV.mi*(2*UAV.BladeR)^2/3;
UAV.Iz=UAV.mi*UAV.rcyl^2/2;
UAV.Ii=[UAV.Ix 0 0;0 UAV.Iy 0;0 0 UAV.Iz];
% Inertial Matrix Iibar
Iibar{1}=UAV.Rbi{1}*UAV.Ii*UAV.Rbi{1}';

UAV.IibarSum=Iibar{1};
for j=2:UAV.nr 
    Iibar{j}=UAV.Rbi{j}*UAV.Ii*UAV.Rbi{j}';
    UAV.IibarSum=UAV.IibarSum+Iibar{j};
end
% ---------------------------------------------------------
% Propeller Aerodynamics Coeff
% ---------------------------------------------------------
UAV.kTi=UAV.finom/UAV.dtinom^2;
%ctaui
% Mznom=Mxynom/4=finom*ArmLength 
% recalling that
% |taudinom|=ctauinom*finom, one has Mznom = finom*ArmLength = ctauinom*finom
% and ctauinom=ArmLength
UAV.ctaui=UAV.ArmLength;
%taudinom=(ctaui)*finom;
Dragfactor=1/3*60/10;
%KFdi
UAV.KFdi=diag([1 1 1])*8e-5*Dragfactor;
%kFdi
UAV.kFdi=8e-5*Dragfactor;
% ---------------------------------------------------------
% Structure Aerodynamics Coeff
% ---------------------------------------------------------
UAV.KFd=diag([0.3 0.3/2 0.15/3])*Dragfactor;
% ---------------------------------------------------------
% Propeller Aerodynamics Coeff
% ---------------------------------------------------------
M=[];
for j=1:UAV.nr
    UAV.mui{j}=UAV.Rbi{j}*par.e3;
    M=[M cross(UAV.pbi{j},UAV.mui{j})+UAV.vsi(j)*UAV.ctaui*UAV.mui{j}];
end
UAV.CtrAllocation=[ones(1,UAV.nr);M];
UAV.invCtrAllocation=pinv(UAV.CtrAllocation);
% ---------------------------------------------------------
% Propeller Hub plus Structure
% ---------------------------------------------------------
UAV.M=UAV.m+UAV.nr*UAV.mi;
UAV.J=UAV.IibarSum+UAV.Ib;
%================================================
%% UAV IC
UAV.p0=[7 0 10]';
%UAV.p0=[4*0 4*0 10]';
%UAV.p0=[par{1}.Cm*par{1}.xm0+par{1}.Yss par{2}.Cm*par{2}.xm0+par{2}.Yss par{3}.Cm*par{3}.xm0+par{3}.Yss]';
UAV.v0=[0 0 0]';
UAV.yaw0=0*45*pi/180;
%UAV.yaw0=par{4}.Cm*par{4}.xm0+par{4}.Yss;

UAV.Omega0=[0 0 0]';
UAV.pitch0=0;UAV.roll0=0;
% Finding the IC of the time derivatives of roll,pitch,yaw 
eul0=[UAV.yaw0 UAV.pitch0 UAV.roll0];
R0=eul2rotm(eul0);
UAV.q0=rotm2quat(R0)';
JacobInv0=[cos(UAV.pitch0) sin(UAV.roll0)*sin(UAV.pitch0) cos(UAV.roll0)*sin(UAV.pitch0);
            0 cos(UAV.roll0)*cos(UAV.pitch0) -sin(UAV.roll0)*cos(UAV.pitch0);
            0 sin(UAV.roll0) cos(UAV.roll0)]/cos(UAV.pitch0);
deul0=JacobInv0*R0*UAV.Omega0;
UAV.dyaw0=deul0(3);UAV.dpitch0=deul0(2);UAV.droll0=deul0(1);
% --------------------------------------------
%
%% INNER Controllers
% --------------------------------------------
% Inner PID Controllers
% --------------------------------------------
%x y z yaw roll pitch
InPID.kp=[0 0 0 0 15 15];
%x y z yaw roll pitch
%InPID.kd=[1/5 1/5 1 1 3.75 3.75];
InPID.kd=[1 1 1 1 3.75 3.75];
%x y z yaw roll pitch
%InPID.ki=[0.1389/20 0.1389/20 0.1389 0.1389 0 0];
InPID.ki=[0.1389 0.1389 0.1389 0.1389 0 0];

InPID.IC=[0 0 0 0]';

%% Drone Parameters Initialization
parDRONE=[];
parDRONE.FLAG_taudist = FLAG_taudist;
parDRONE.FLAG_wind = FLAG_wind;

parDRONE.UAV=UAV;
parDRONE.InPID=InPID;
parDRONE.g=par.g;
parDRONE.e3=par.e3;

parDRONE.gpx=parDRONE.InPID.kd(1);
parDRONE.gix=parDRONE.InPID.ki(1);
parDRONE.gpy=parDRONE.InPID.kd(2);
parDRONE.giy=parDRONE.InPID.ki(2);
parDRONE.gpz=parDRONE.InPID.kd(3);
parDRONE.giz=parDRONE.InPID.ki(3);
parDRONE.Af=diag([-(parDRONE.gix/parDRONE.gpx) -(parDRONE.giy/parDRONE.gpy) -(parDRONE.giz/parDRONE.gpz)]);
parDRONE.Bf=diag([1/parDRONE.gpx 1/parDRONE.gpy 1/parDRONE.gpz]);


%% Drone Signals INITIALIZATION
sigDRONE=[];

sigDRONE.buff=[];

sigDRONE.xp=[UAV.p0;UAV.v0;UAV.q0;UAV.Omega0];
sigDRONE.intx=0; 
sigDRONE.inty=0; 
sigDRONE.intz=0; 
sigDRONE.intyaw=0; 
sigDRONE.intdhat=[0;0];
          

sigDRONE.xf=[0;0;0];
sigDRONE.xDOFdc=0;
sigDRONE.yDOFdc=0;
sigDRONE.zDOFdc=0;
sigDRONE.yawDOFdc=0;


[sigDRONE]=D.droneStates2dofStates(sigDRONE);


%% Wind

timeWind=[0:par.hc:floor(par.Tsimu/par.h)];

% Wind Velocity - Measured with an anemometer
load anemometer.mat
twind=anemometer(:,1)-anemometer(1,1);

windXcase1=interp1(twind,anemometer(:,2),timeWind);
windYcase1=interp1(twind,anemometer(:,3),timeWind);
windZcase1=interp1(twind,anemometer(:,4),timeWind);

% Wind Velocity - Artificial 
windXcase2=interp1(linspace(0,par.Tsimu,10),4*[0 0 1 1 2 2 3 3 2 2],timeWind);
windYcase2=interp1(linspace(0,par.Tsimu,10),2*[0 0 -2 -2 -2 -2 -2 3 3 3],timeWind);
windZcase2=interp1(linspace(0,par.Tsimu,10),1*[0 0 2 2 3 3 4 4 0 0],timeWind);

windXcase3=interp1(linspace(0,180/36,10),4*[0 0 1 1 2 2 3 3 2 2],timeWind);
windYcase3=interp1(linspace(0,180/36,10),2*[0 0 2 2 2 2 2 2 2 2],timeWind);
windZcase3=interp1(linspace(0,180/36,10),1*[0 0 2 2 3 3 4 4 2 2],timeWind);

% Wind
windX=(windXcase1+windXcase2)/30;
windY=(windYcase1+windYcase2)/30;
windZ=(windZcase1+windZcase2)/30;


% FIM=min(find(isnan(windX)==1))-1;
% TFIM=twind(FIM);
% 
% INDdist=min(find(twind>TFIM/2));
% 
% windX(INDdist:end)=windX(INDdist:end)+1;


sigDRONE.vwAnemometer=[windX(1);windY(1);windZ(1)];
sigDRONE.vw=[0;0;0];
sigDRONE.dthetaictrl=zeros(UAV.nr,1);
[sigDRONE]=D.DragEffects(parDRONE,sigDRONE);