clear all
close all

HH=[1/100 1/50 1/25 1/10 1/4 1/1];
QQ=[10 1 1e-1 1e-2 1e-3 1e-4];
gc=0.5;
R=1;
Qe=1e-3;

for ii=1:length(HH)
    h=HH(ii);
    Qe=QQ(4);

    %% Plant
    PAR.kp=1.5;
    PAR.ap=PAR.kp;
    PAR.Ac=[0 1;0 -PAR.ap];PAR.Bc=[0 PAR.kp]';PAR.Cc=[1 0];PAR.Dc=0; 
    PAR.apn=PAR.ap*1.2;
    PAR.kpn=PAR.kp*1.2;
    sysc=ss(PAR.Ac,PAR.Bc,PAR.Cc,PAR.Dc);
    PAR.np=max(size(PAR.Ac));
    sysZOH=c2d(sysc,h,'zoh');
    PAR.Ad=sysZOH.a;PAR.Bd=sysZOH.b;PAR.Cd=sysZOH.c;

    %% Reference
    syms ts real
    PAR.c1=5;PAR.c2=3;PAR.c3=3*0.1571/3;PAR.c4=5;
    PAR.ymtilde=((PAR.c1-PAR.c2)*cos(PAR.c3*ts)+PAR.c4*cos(((PAR.c1-PAR.c2)*PAR.c3/PAR.c2)*ts));
    [PAR.Am,PAR.Cm,PAR.nm,PAR.m0]=Func.ParRef(PAR.ymtilde,h);


    %% Augumeted System 
    PAR.Aa=[PAR.Ad zeros(PAR.np,1) zeros(PAR.np,PAR.nm);
    -h*PAR.Cd 1 zeros(1,PAR.nm);
    zeros(PAR.nm,PAR.np) zeros(PAR.nm,1) PAR.Am];
    PAR.Ba=[PAR.Bd;0;zeros(PAR.nm,1)];
    PAR.Ca=[PAR.Cd -1/h -PAR.Cm];
    PAR.na=max(size(PAR.Aa));
    PAR.ntheta=(PAR.na+1)*(PAR.na+2)/2;

    %% Bar System
    PAR.g=gc^h;

    PAR.Aabar=sqrt(PAR.g)*PAR.Aa;
    PAR.Babar=sqrt(PAR.g)*PAR.Ba;
    PAR.Cabar=PAR.Ca;

    %% "LQR"
    PAR.R=R;
    PAR.Qe=Qe;

    PAR.Qa=PAR.Ca'*PAR.Qe*PAR.Ca;

    % Optimum Gain via ARE
    [PAR.Fstar,PAR.Pstar,PAR.CLPstar] = dlqr(PAR.Aabar,PAR.Babar,PAR.Qa,PAR.R);

    EE(:,ii)=abs(eig(PAR.Aabar-PAR.Babar*PAR.Fstar));
    F(:,ii)=PAR.Fstar';

end

plot(EE(1,:))