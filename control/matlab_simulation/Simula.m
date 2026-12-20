
%clear all




%% CONFIG SIMULATION
FLAG_CONTINUOUS=1;
FLAG_OPT = 1;
FLAG_taudist = 0;
FLAG_wind = 0;
CLOSELOOP='WithDrone';
%CLOSELOOP='WithLP';

RLon=0;

% Struct of Parameters (par) and Signals (sig)
par=[];sig=[];

% Sampling time (h) and integration step (hc)

par.h=0.02;
par.hc=par.h/10;
%par.h=1/4;
%par.hc=par.h/10;


par.Tsimu=30*4;
par.Twindown=par.Tsimu/3;
par.N=floor(par.Twindown/par.h);

par.g=10;
par.e3=[0 0 1]';


%% DRONE Initialization
DroneINIT;

%% Linear Plants State and Disturbance Initialization
sigLP.xDOFxc=sigDRONE.xDOFxc;
sigLP.yDOFxc=sigDRONE.yDOFxc;
sigLP.yawDOFxc=sigDRONE.yawDOFxc;
sigLP.zDOFxc=sigDRONE.zDOFxc;
sigLP.xDOFdc=0;
sigLP.yDOFdc=0;
sigLP.zDOFdc=0;
sigLP.yawDOFdc=0;
sigLP.xDOFd=0;
sigLP.yDOFd=0;
sigLP.zDOFd=0;
sigLP.yawDOFd=0;

sigLP.FlagTypeDisturbance=1;



%% DOF States and Disturbances Initialization

if (par.h==0.25 && FLAG_OPT == 0)
    FLAGupdateFGAIN=1;
    Qe=1/100;R=1;g=0.5^par.h;ki=100000;FINITfactor=1;kpINITfactor=1/10;RLSTHETA0factor=1;Anoise=0;
end

if (par.h==0.02 && FLAG_OPT == 0)
    FLAGupdateFGAIN=0;
    %Qe=1e-4;R=1;g=0.5^par.h;
    %Qe=0.001220271700242;R=1.425523727898518;g=0.989999999429862;
    Qe=1.140498595591045e-04;R=0.489168413392164;g=0.989999999986899;
    ki=1000000;FINITfactor=1;kpINITfactor=1/10;RLSTHETA0factor=1;Anoise=0;
end

if (par.h==0.02 && FLAG_OPT == 1)
    FLAGupdateFGAIN=0;
    ki=1000000;FINITfactor=1;kpINITfactor=1/10;RLSTHETA0factor=1;Anoise=0;
end

parxDOF.DOF='xDOF';
parxDOF.Qe=Qe;parxDOF.R=R;parxDOF.g=g;parxDOF.ki=ki;parxDOF.FINITfactor=FINITfactor;parxDOF.kpINITfactor=kpINITfactor;parxDOF.RLSTHETA0factor=RLSTHETA0factor;parxDOF.Anoise=Anoise;
parxDOF.FLAGupdateFGAIN=FLAGupdateFGAIN;

paryDOF.DOF='yDOF';
paryDOF.Qe=Qe;paryDOF.R=R;paryDOF.g=g;paryDOF.ki=ki;paryDOF.FINITfactor=FINITfactor;paryDOF.kpINITfactor=kpINITfactor;paryDOF.RLSTHETA0factor=RLSTHETA0factor;paryDOF.Anoise=Anoise;
paryDOF.FLAGupdateFGAIN=FLAGupdateFGAIN;

parzDOF.DOF='zDOF';
parzDOF.Qe=Qe;parzDOF.R=R;parzDOF.g=g;parzDOF.ki=ki;parzDOF.FINITfactor=FINITfactor;parzDOF.kpINITfactor=kpINITfactor;parzDOF.RLSTHETA0factor=RLSTHETA0factor;parzDOF.Anoise=Anoise;
parzDOF.FLAGupdateFGAIN=FLAGupdateFGAIN;

paryawDOF.DOF='yawDOF';
paryawDOF.Qe=Qe;paryawDOF.R=R;paryawDOF.g=g;paryawDOF.ki=ki;paryawDOF.FINITfactor=FINITfactor;paryawDOF.kpINITfactor=kpINITfactor;paryawDOF.RLSTHETA0factor=RLSTHETA0factor;paryawDOF.Anoise=Anoise;
paryawDOF.FLAGupdateFGAIN=FLAGupdateFGAIN;



%% x-DOF Initialization
sigxDOF=[];%parxDOF=[];
[sigxDOF,parxDOF]=Func.initLQTiRL(parxDOF,sigxDOF,par.h);
switch CLOSELOOP
    case 'WithDrone'
        % Replacing DOFs States by the Drone States
        sigxDOF.x=sigDRONE.xDOFxc;
        % DOF Equivalent Input Disturbances
        sigxDOF.d=sigDRONE.xDOFdc;
    case 'WithLP'
        % Replacing DOFs States by the Linear Plant States
        sigxDOF.x=sigLP.xDOFxc;
        % DOF Equivalent Input Disturbances
        sigxDOF.d=sigLP.xDOFdc;
end
sigxDOF.xold=sigxDOF.x;
sigxDOF.yold=parxDOF.Cd*sigxDOF.xold;
%sigxDOF.uold=0; 
sigxDOF.uold=sigxDOF.F{1}(4:end)*sigxDOF.m+sigxDOF.F{1}(3)*par.h*(parxDOF.yss-sigxDOF.yold);
%% y-DOF Initialization
sigyDOF=[];%paryDOF=[];
[sigyDOF,paryDOF]=Func.initLQTiRL(paryDOF,sigyDOF,par.h);
switch CLOSELOOP
    case 'WithDrone'
        % Replacing DOFs States by the Drone States
        sigyDOF.x=sigDRONE.yDOFxc;
        % DOF Equivalent Input Disturbances
        sigyDOF.d=sigDRONE.yDOFdc;
    case 'WithLP'
        % Replacing DOFs States by the Linear Plant States
        sigyDOF.x=sigLP.yDOFxc;
        % DOF Equivalent Input Disturbances
        sigyDOF.d=sigLP.yDOFdc;
end
sigyDOF.xold=sigyDOF.x;
sigyDOF.yold=paryDOF.Cd*sigyDOF.xold;
%sigyDOF.uold=0;
%sigyDOF.uold=sigyDOF.F{1}(4:end)*sigyDOF.m;
sigyDOF.uold=sigyDOF.F{1}(4:end)*sigyDOF.m+sigyDOF.F{1}(3)*par.h*(paryDOF.yss-sigyDOF.yold);
%% z-DOF Initialization
sigzDOF=[];%parzDOF=[];
[sigzDOF,parzDOF]=Func.initLQTiRL(parzDOF,sigzDOF,par.h);
switch CLOSELOOP
    case 'WithDrone'
        % Replacing DOFs States by the Drone States
        sigzDOF.x=sigDRONE.zDOFxc;
        % DOF Equivalent Input Disturbances
        sigzDOF.d=sigDRONE.zDOFdc;
    case 'WithLP'
        % Replacing DOFs States by the Linear Plant States
        sigzDOF.x=sigLP.zDOFxc;
        % DOF Equivalent Input Disturbances
        sigzDOF.d=sigLP.zDOFdc;
end
sigzDOF.xold=sigzDOF.x;
sigzDOF.yold=parzDOF.Cd*sigzDOF.xold;
%sigzDOF.uold=0; 
sigzDOF.uold=sigzDOF.F{1}(4:end)*sigzDOF.m;
%% yaw-DOF Initialization
sigyawDOF=[];%paryawDOF=[];
[sigyawDOF,paryawDOF]=Func.initLQTiRL(paryawDOF,sigyawDOF,par.h);
switch CLOSELOOP
    case 'WithDrone'
        % Replacing DOFs States by the Drone States
        sigyawDOF.x=sigDRONE.yawDOFxc;
        % DOF Equivalent Input Disturbances
        sigyawDOF.d=sigDRONE.yawDOFdc;
    case 'WithLP'
        % Replacing DOFs States by the Linear Plant States
        sigyawDOF.x=sigLP.yawDOFxc;
        % DOF Equivalent Input Disturbances
        sigyawDOF.d=sigLP.yawDOFdc;
end
sigyawDOF.xold=sigyawDOF.x;
sigyawDOF.yold=paryawDOF.Cd*sigyawDOF.xold;
%sigyawDOF.uold=0; 
sigyawDOF.uold=sigyawDOF.F{1}(4:end)*sigyawDOF.m;
%             



%% SIMULATION
Tc=0;
Td=0;
k=1;i=0;td=0;tc=0;tw=1;

sigxDOF.i=0;
sigxDOF.k=1;
sigyDOF.i=0;
sigyDOF.k=1;
sigzDOF.i=0;
sigzDOF.k=1;
sigyawDOF.i=0;
sigyawDOF.k=1;


while (td<floor(par.Tsimu/par.h))
    
    %% x-DOF Outer Controller
    [sigxDOF]=Func.controlLQTi(parxDOF,sigxDOF,par.h,Td);
    if (RLon)
        [sigxDOF]=Func.controlRLtype2(parxDOF,sigxDOF,Td,td,par.N,par.h); 
    end
    %% y-DOF Outer Controller
    [sigyDOF]=Func.controlLQTi(paryDOF,sigyDOF,par.h,Td);
    if (RLon)
        [sigyDOF]=Func.controlRLtype2(paryDOF,sigyDOF,Td,td,par.N,par.h);  
    end
    %% z-DOF Outer Controller
    [sigzDOF]=Func.controlLQTi(parzDOF,sigzDOF,par.h,Td);
    if (RLon)
        [sigzDOF]=Func.controlRLtype2(parzDOF,sigzDOF,Td,td,par.N,par.h);    
    end
    %% yaw-DOF Outer Controller
    [sigyawDOF]=Func.controlLQTi(paryawDOF,sigyawDOF,par.h,Td);
    if (RLon)
        [sigyawDOF]=Func.controlRLtype2(paryawDOF,sigyawDOF,Td,td,par.N,par.h);  
    end
   
    %% Drone Control
    sigDRONE.ux=sigxDOF.u;
    sigDRONE.uy=sigyDOF.u;
    sigDRONE.uz=sigzDOF.u;
    sigDRONE.uyaw=sigyawDOF.u;
    [sigDRONE]=D.DRONEcontrol(parDRONE,sigDRONE,par.h);
    

    
    %% WRITE uk: 
    if (FLAG_CONTINUOUS)
        for substeps=1:par.h/par.hc
            %% Drone Non Linear Plant
            if(Tc>=120*0.35 && Tc<=120*0.75 && 0)
                d=2;
                windX(tc+1) = windX(tc+1) + d;
                windY(tc+1) = windY(tc+1) + d;
                windZ(tc+1) = windZ(tc+1) + d;
            end
            [sigDRONE]=D.DRONEplant(parDRONE,sigDRONE,windX,windY,windZ,tc+1,Tc,par.hc);
            
            %% Continuous Linear Plant
            %[sigLP]=Func.DisturbanceContinuousLP(sigLP,sigDRONE,Tc);
            
            [sigLP]=Func.ContinuousLPxDOF(sigLP,parxDOF,sigxDOF,par.hc);
            [sigLP]=Func.ContinuousLPyDOF(sigLP,paryDOF,sigyDOF,par.hc);
            [sigLP]=Func.ContinuousLPzDOF(sigLP,parzDOF,sigzDOF,par.hc);
            [sigLP]=Func.ContinuousLPyawDOF(sigLP,paryawDOF,sigyawDOF,par.hc);

            %% Update Continuous Time
            Tc=Tc+par.hc;
            tc=tc+1;
            tw=tw+1;
        end
        %% Discrete State Update
        switch CLOSELOOP
            case 'WithLP'
                sigxDOF.x=sigLP.xDOFxc;
                sigyDOF.x=sigLP.yDOFxc;
                sigzDOF.x=sigLP.zDOFxc;
                sigyawDOF.x=sigLP.yawDOFxc;
                sigxDOF.d=sigLP.xDOFdc;% just for visualization
                sigyDOF.d=sigLP.yDOFdc;% just for visualization
                sigzDOF.d=sigLP.zDOFdc;% just for visualization
                sigyawDOF.d=sigLP.yawDOFdc;% just for visualization
            case 'WithDrone'
                sigxDOF.x=sigDRONE.xDOFxc;
                sigyDOF.x=sigDRONE.yDOFxc;
                sigzDOF.x=sigDRONE.zDOFxc;
                sigyawDOF.x=sigDRONE.yawDOFxc;
                sigxDOF.d=sigDRONE.xDOFdc;% just for visualization
                sigyDOF.d=sigDRONE.yDOFdc;% just for visualization
                sigzDOF.d=sigDRONE.zDOFdc;% just for visualization
                sigyawDOF.d=sigDRONE.yawDOFdc;% just for visualization
        end
    else
        %% Discrete Disturbance
        if (Td>1*60)
            sigxDOF.d=0.5*0;
            sigyDOF.d=0.5*0;
            sigzDOF.d=0.5*0;
            sigyawDOF.d=0.5*0;
        else
            sigxDOF.d=0;
            sigyDOF.d=0;
            sigzDOF.d=0;
            sigyawDOF.d=0;
        end
        %% Discrete State Update
        sigxDOF.x=parxDOF.Ad*sigxDOF.x+parxDOF.Bd*(sigxDOF.u+sigxDOF.d);
        sigyDOF.x=paryDOF.Ad*sigyDOF.x+paryDOF.Bd*(sigyDOF.u+sigyDOF.d);
        sigzDOF.x=parzDOF.Ad*sigzDOF.x+parzDOF.Bd*(sigzDOF.u+sigzDOF.d);
        sigyawDOF.x=paryawDOF.Ad*sigyawDOF.x+paryawDOF.Bd*(sigyawDOF.u+sigyawDOF.d);
    end
    
    %% Update Dicrete Time
    Td=Td+par.h;
    td=td+1;
end
%PLOT1
%PLOT2


