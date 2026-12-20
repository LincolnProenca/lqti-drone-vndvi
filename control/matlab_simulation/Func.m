classdef Func
    methods(Static)
        function [sigLP]=DisturbanceContinuousLP(sigLP,sigDRONE,T)
            switch sigLP.FlagTypeDisturbance
                case 1
                    if (T>1*60)
                        sigLP.xDOFdc=0.5*0;
                        sigLP.yDOFdc=0.5*0;
                        sigLP.zDOFdc=0.5*0;
                        sigLP.yawDOFdc=0.5*0;
                    else
                        sigLP.xDOFdc=0;
                        sigLP.yDOFdc=0;
                        sigLP.zDOFdc=0;
                        sigLP.yawDOFdc=0;
                    end
                case 2
                    sigLP.xDOFdc=sigDRONE.xDOFdc;
                    sigLP.yDOFdc=sigDRONE.yDOFdc;
                    sigLP.zDOFdc=sigDRONE.zDOFdc;
                    sigLP.yawDOFdc=sigDRONE.yawDOFdc;
            end
        end
        function [sigLP]=ContinuousLPxDOF(sigLP,par,sig,hc)
            sigLP.xDOFxc=sigLP.xDOFxc+hc*(par.Ac*sigLP.xDOFxc+par.Bc*(sig.u+sigLP.xDOFdc));
        end
        function [sigLP]=ContinuousLPyDOF(sigLP,par,sig,hc)
            sigLP.yDOFxc=sigLP.yDOFxc+hc*(par.Ac*sigLP.yDOFxc+par.Bc*(sig.u+sigLP.yDOFdc));
        end
        function [sigLP]=ContinuousLPzDOF(sigLP,par,sig,hc)
            sigLP.zDOFxc=sigLP.zDOFxc+hc*(par.Ac*sigLP.zDOFxc+par.Bc*(sig.u+sigLP.zDOFdc));
        end
        function [sigLP]=ContinuousLPyawDOF(sigLP,par,sig,hc)
            sigLP.yawDOFxc=sigLP.yawDOFxc+hc*(par.Ac*sigLP.yawDOFxc+par.Bc*(sig.u+sigLP.yawDOFdc));
        end
        
        
        
        %% LQT-I Control for the xDOF
        function out=H(par,h,kp,F)
        %function out=H(par,h,kp,F,np,nm,Am,g,Qa,R,na)
            
            Am=par.Am;
            na=par.na;
            np=par.np;
            nm=par.nm;
            g=par.g;
            Qa=par.Qa;
            R=par.R;
            
            
            %% Discrete Plant
            Ad=[1 -(exp(-h*kp) - 1)/kp;
                0 exp(-h*kp)];
            
            Bd=[(exp(-h*kp) + h*kp - 1)/kp;
                 1 - exp(-h*kp)];
             
            Cd=[1 0];
            
           
            %% Augumented System: Just Plant and Generator
            Aa=[Ad zeros(np,1) zeros(np,nm);
               -h*Cd 1 zeros(1,nm);
               zeros(nm,np) zeros(nm,1) Am];
            Ba=[Bd;0;zeros(nm,1)];
            
            Aabar=sqrt(g)*Aa;
            Babar=sqrt(g)*Ba;
            
            Acal=[Aabar Babar;
                  -F*Aabar -F*Babar];
            Qcal=[Qa zeros(na,1);
               zeros(1,na) R];
            out=dlyap(Acal',Qcal);
        end
      
        %function [sig,par]=initLQTiRL(DOF,par,sig,h,Qe,R,gc,ki,FINITfactor,kpINITfactor,RLSTHETA0factor,Anoise)
        function [sig,par]=initLQTiRL(par,sig,h)
            
            
            % ----------------------------------------------------------------
            % Specific for Each DOF
            % ----------------------------------------------------------------
            switch (par.DOF)
                case 'xDOF'
                    %% Plant
                    par.kp=1.5;
                    par.ap=par.kp;
                    par.Ac=[0 1;0 -par.ap];par.Bc=[0 par.kp]';par.Cc=[1 0];par.Dc=0; 
                    par.apn=par.ap*1.2;
                    par.kpn=par.kp*1.2;
                    sysc=ss(par.Ac,par.Bc,par.Cc,par.Dc);
                    par.np=max(size(par.Ac));
                    sysZOH=c2d(sysc,h,'zoh');
                    par.Ad=sysZOH.a;par.Bd=sysZOH.b;par.Cd=sysZOH.c;
                    
                    par.kpmin=par.kp/100;
                    par.kpmax=par.kp*2;

                    %% Reference
                    syms ts real
                    
                    par.c1=5;par.c2=3;par.c3=3*0.1571/3;par.c4=5;
                    par.ymtilde=((par.c1-par.c2)*cos(par.c3*ts)+par.c4*cos(((par.c1-par.c2)*par.c3/par.c2)*ts));
                    [par.Am,par.Cm,par.nm,par.m0]=Func.ParRef(par.ymtilde,h);
                    
                    
                    
                    par.yss=2;
                    sig.m=par.m0;
               case 'yDOF'
                    %% Plant
                    par.kp=1.5;
                    par.ap=par.kp;
                    par.Ac=[0 1;0 -par.ap];par.Bc=[0 par.kp]';par.Cc=[1 0];par.Dc=0; 
                    par.apn=par.ap*1.2;
                    par.kpn=par.kp*1.2;
                    sysc=ss(par.Ac,par.Bc,par.Cc,par.Dc);
                    par.np=max(size(par.Ac));
                    sysZOH=c2d(sysc,h,'zoh');
                    par.Ad=sysZOH.a;par.Bd=sysZOH.b;par.Cd=sysZOH.c;

                    par.kpmin=par.kp*1e-4;
                    par.kpmax=par.kp*2;

                    %% Reference
                    syms ts real
                    % ----------------------------------------------------------------
                    par.c1=5;par.c2=3;par.c3=3*0.1571/3;par.c4=5;
                    par.ymtilde=((par.c1-par.c2)*sin(par.c3*ts)-par.c4*sin(((par.c1-par.c2)*par.c3/par.c2)*ts));
                    [par.Am,par.Cm,par.nm,par.m0]=Func.ParRef(par.ymtilde,h);
                    
                    par.yss=2;
                    sig.m=par.m0;
               case 'zDOF'
                    %% Plant
                    par.kp=1.5;
                    par.ap=par.kp;
                    par.Ac=[0 1;0 -par.ap];par.Bc=[0 par.kp]';par.Cc=[1 0];par.Dc=0; 
                    par.apn=par.ap*1.2;
                    par.kpn=par.kp*1.2;
                    sysc=ss(par.Ac,par.Bc,par.Cc,par.Dc);
                    par.np=max(size(par.Ac));
                    sysZOH=c2d(sysc,h,'zoh');
                    par.Ad=sysZOH.a;par.Bd=sysZOH.b;par.Cd=sysZOH.c;

                    par.kpmin=par.kp*1e-4;
                    par.kpmax=par.kp*2;

                    %% Reference
                    syms ts real
                    % ----------------------------------------------------------------
                    par.c1=1;par.c2=3*0.1571/10;
                    par.ymtilde=par.c1*cos(par.c2*ts);
                    [par.Am,par.Cm,par.nm,par.m0]=Func.ParRef(par.ymtilde,h);
                     
                    par.yss=10;
                    sig.m=par.m0;
               case 'yawDOF'
                    %% Plant
                    par.kp=1.5;
                    par.ap=par.kp;
                    par.Ac=[0 1;0 -par.ap];par.Bc=[0 par.kp]';par.Cc=[1 0];par.Dc=0; 
                    par.apn=par.ap*1.2;
                    par.kpn=par.kp*1.2;
                    sysc=ss(par.Ac,par.Bc,par.Cc,par.Dc);
                    par.np=max(size(par.Ac));
                    sysZOH=c2d(sysc,h,'zoh');
                    par.Ad=sysZOH.a;par.Bd=sysZOH.b;par.Cd=sysZOH.c;

                    par.kpmin=par.kp*1e-4;
                    par.kpmax=par.kp*2;

                    %% Reference
                    syms ts real
                    % ----------------------------------------------------------------
                    par.c1=45*pi/180;par.c2=3*0.1571/20;
                    par.ymtilde=par.c1*cos(par.c2*ts);
                    [par.Am,par.Cm,par.nm,par.m0]=Func.ParRef(par.ymtilde,h);
                    
                    par.yss=0;
                    sig.m=par.m0;                 
            end
            % ----------------------------------------------------------------
            % For All DOFs
            % ----------------------------------------------------------------
            
            %% Augumeted System 
            par.Aa=[par.Ad zeros(par.np,1) zeros(par.np,par.nm);
            -h*par.Cd 1 zeros(1,par.nm);
            zeros(par.nm,par.np) zeros(par.nm,1) par.Am];
            par.Ba=[par.Bd;0;zeros(par.nm,1)];
            par.Ca=[par.Cd -1/h -par.Cm];
            par.na=max(size(par.Aa));
            par.ntheta=(par.na+1)*(par.na+2)/2;
            
            %% Bar System
            %par.g=gc^h;
            
            par.Aabar=sqrt(par.g)*par.Aa;
            par.Babar=sqrt(par.g)*par.Ba;
            par.Cabar=par.Ca;
            
            %% "LQR"
            %par.R=R;
            %par.Qe=Qe;
            
            par.Qa=par.Ca'*par.Qe*par.Ca;
            
            % Optimum Gain via ARE
            [par.Fstar,par.Pstar,par.CLPstar] = dlqr(par.Aabar,par.Babar,par.Qa,par.R);

            par.Hbarstar=Func.H(par,h,par.kp,par.Fstar);
            %par.Hbarstar=Func.H(h,par.kp,par.Fstar,par.np,par.nm,par.Am,par.g,par.Qa,par.R,par.na);
            par.THETAstar=Func.FromPtoTHETA(par.Hbarstar);
            
            par.Aa1=[par.Ad zeros(par.np,1);
            -h*par.Cd 1];
            par.Ba1=[par.Bd;0];
            
            %% Initialize Feedback Gain
            sig.F{1}=par.Fstar*par.FINITfactor;
            
            %max(abs(eig(par.Aa1-par.Ba1*sig.F{1}(1:3))))
            
            switch (par.DOF)
                case 'xDOF'
                    % Verify if the Initial Gain F is a Stabilizing Gain
                    if (max(abs(eig(par.Aabar-par.Babar*sig.F{1})))<1)
                        %disp('xDOF: Initial Gain is a Stabilizing Gain')    
                    else
                        disp('xDOF: Initial Gain is NOT a Stabilizing Gain')    
                    end
                case 'yDOF'
                    % Verify if the Initial Gain F is a Stabilizing Gain
                    if (max(abs(eig(par.Aabar-par.Babar*sig.F{1})))<1)
                        %disp('yDOF: Initial Gain is a Stabilizing Gain')    
                    else
                        disp('yDOF: Initial Gain is NOT a Stabilizing Gain')    
                    end
                case 'zDOF'
                    % Verify if the Initial Gain F is a Stabilizing Gain
                    if (max(abs(eig(par.Aabar-par.Babar*sig.F{1})))<1)
                        %disp('zDOF: Initial Gain is a Stabilizing Gain')    
                    else
                        disp('zDOF: Initial Gain is NOT a Stabilizing Gain')    
                    end
                case 'yawDOF'
                    % Verify if the Initial Gain F is a Stabilizing Gain
                    if (max(abs(eig(par.Aabar-par.Babar*sig.F{1})))<1)
                        %disp('yawDOF: Initial Gain is a Stabilizing Gain')    
                    else
                        disp('yawDOF: Initial Gain is NOT a Stabilizing Gain')    
                    end
            end
            
            %% Initialize Integrator Gain and Initial Condition for the kp Adaptation 
            %par.ki=ki;
            sig.ukp=par.kp*par.kpINITfactor; 
            sig.ukpSAT=Func.Saturation(sig.ukp,par.kpmin,par.kpmax);
                
            %% Initialize the RLS
            % -----------------------------------------------
            % From F to H (with plant kp): via dlyap
            % -----------------------------------------------
            % par.Acal=[par.Aabar par.Babar;
            %       -sig.F{1}*par.Aabar -sig.F{1}*par.Babar];
            % par.Qcal=[par.Qa zeros(par.na,1);
            %        zeros(1,par.na) par.R];
            % par.H0=dlyap(par.Acal',par.Qcal);
            
            % -----------------------------------------------
            % From F to H (with plant kp): via Power Series
            % -----------------------------------------------
            % par.Qaux=par.Qa+sig.F{1}'*par.R*sig.F{1};
            % par.Aabarcal=par.Aabar-par.Babar*sig.F{1};
            % par.P=par.Qaux;
            % for j=1:5000
            %     par.P=par.P+(par.Aabarcal^j)'*par.Qaux*(par.Aabarcal^j);
            % end
            % par.H0=[par.Qa+par.Aabar'*par.P*par.Aabar par.Aabar'*par.P*par.Babar;
            %          par.Babar'*par.P*par.Aabar par.R+par.Babar'*par.P*par.Babar];
            
            
            % -----------------------------------------------
            % From F and kp to H  (with arbitrary kp): via dlyap
            % -----------------------------------------------
            %par.H0=Func.H(h,sig.ukp,sig.F{1},par.np,par.nm,par.Am,par.g,par.Qa,par.R,par.na);
            par.H0=Func.H(par,h,sig.ukp,sig.F{1});
            sig.Hhat=par.H0;
            % -----------------------------------------------
            % From Hhat to THETA
            % -----------------------------------------------
            par.THETA0=Func.FromPtoTHETA(sig.Hhat);
            % -----------------------------------------------
            % RLS Initializatiuon
            % -----------------------------------------------
            par.Prls0=(1e-6)*eye(par.ntheta);
            sig.THETAhat=[];sig.Prls=[];
            sig.THETAhat{1}(:,1)=par.THETA0*par.RLSTHETA0factor;%*0.8;
            sig.Prls{1}{1}=par.Prls0;
            
            %% FLAG
            %sig.FlagHestimationType=FlagHestimationType;
            %sig.FlagBatchType=FlagBatchType;
                             
            %% Noise
            %par.Anoise=Anoise;

            %% Buffers for LOG
            sig.buff1=[];
            sig.buff2=[];
            sig.buff3=[];
            sig.buffBATCH=[];
            
            sig.ef=0;

            
        end
        
      
        function [sig]=controlLQTi(par,sig,h,Td)
            %% Read Plant and Reference States at k
            % x, m
            sig.ym=par.Cm*sig.m;

            %% Calculate u at k
            % Read Plant output
            sig.y=par.Cd*sig.x;
            % Tilde State at k 
            sig.tildex=sig.x-sig.xold;
            % Tilde Integrator at k
            sig.tildemu=h*(par.yss-sig.yold);
            
            % Augumented State at k -- Plant, Integrator and Reference
            sig.tildez=[sig.tildex;sig.tildemu;sig.m];
            % Tilde Discrete Plant Control Signal at k
            sig.tildeu=-sig.F{sig.k}*sig.tildez;
            % Compute the Control at k
            sig.u=sig.uold+sig.tildeu;
            
            %% Save Data
            sig.yd=sig.ym+par.yss;
            sig.e=sig.y-sig.yd;
            % Discrete Plant Output at t
            %if(Td>20)
            %    sig.u=square(0.5*Td);
            %end
            sig.buff1=[sig.buff1;Td sig.y sig.yd sig.u sig.x(2)];
    
            

            %% Storage previous signals
            sig.xold=sig.x;
            sig.uold=sig.u;
            sig.yold=sig.y;
            
            %% Update Reference
            sig.m=par.Am*sig.m; 
            
        end
        
        function [sig]=controlRLtype1(par,sig,Td,td,N,h)
            %% RL Signals at k   
            % Compute the Reward at k
            sig.r=-sig.tildez'*par.Qa*sig.tildez-sig.tildeu'*par.R*sig.tildeu;

            % Compute L at k
            sig.L=[sig.tildez;sig.tildeu];
            % Compute vec-Signal at k 
            sig.Lvec=Func.Fromx2xvec(sig.L);
            
            
            % Just for Test
            sig.TH=-sig.L'*sig.Hhat*sig.L; 
            %% Using Signals at k-1
            if (td>0)
                %% Compute vec-Signal at k-1 using signal at k 
                sig.phiold=sig.Lvecold-par.g*sig.Lvec;
                
                
                % Just for Test: Compute Signal at k-1
                sig.THold=-sig.Lold'*sig.Hhat*sig.Lold;

                % Just for Test: Compute H-Signals at k-1 using signal at k
                sig.THrold=sig.THold-par.g*sig.TH;
                sig.eHr=sig.rold-sig.THrold;

                % Just for Test: Compute vec-Signals at k-1 using signal at k
                sig.TVecrold=sig.phiold'*Func.FromPtoTHETA(sig.Hhat);
                sig.eVecr=sig.rold-sig.TVecrold;
               
                
                

                sig.buff2=[sig.buff2;Td sig.eHr sig.eVecr];
                %% THETA Estimation (via kp) 
                %% kp-Windown
                % -------------------------
                % kp-Windown
                % -------------------------

                %sig.er=sig.rold-sig.phiold'*sig.THETAhat{sig.k}(:,sig.i);

                %aux2=sig.er
                sig.buff3=[sig.buff3;Td sig.eVecr sig.ukp sig.ef sig.ukpSAT];

                sig.ukpSAT=Func.Saturation(sig.ukp,par.kpmin,par.kpmax);
                sig.eSAT=(sig.ukpSAT-sig.ukp);
                sig.ei=sig.eVecr+0e-3/2*sig.eSAT;
                %sig.ei=sig.ef-0*sig.eSAT;
                %
                
                %if (sig.eSAT==0)
                %   Ki=par.ki;
                %else
                %    Ki=par.ki/100;
                %end
                %sig.ukp=sig.ukp+par.ki*h*sig.eVecr;
                %sig.ukp=sig.ukp+par.ki*h*sig.ef;
                sig.ukp=sig.ukp+par.ki*h*sig.ei;
                
                
                tau=10*h;
                sig.ef=sig.ef+(h/tau)*(-sig.ef+sig.eVecr);
                
                %sig.ukp=sig.ukp+par.ki*h*sig.er;

                %sig.Hhat=Func.H(h,sig.ukp,sig.F{sig.k},par.np,par.nm,par.Am,par.g,par.Qa,par.R,par.na);
                sig.Hhat=Func.H(par,h,sig.ukpSAT,sig.F{sig.k});

                %sig.THETAhat{sig.k}(:,sig.i+1)=Func.FromPtoTHETA(sig.Hhat);

            end
            %% Update Batch Control
            if (sig.i<N-1)       
                sig.i=sig.i+1;
            else
                %% H Estimation and Gain Upadate
                % -------------------------
                % kp-Windown
                % -------------------------
                %% Next Window Data and Gain Update
                sig.i=1;
                sig.k=sig.k+1;

                if (par.FLAGupdateFGAIN)
                    sig.F{sig.k}=inv(sig.Hhat(par.na+1,par.na+1))*sig.Hhat(par.na+1,1:end-1);
                else
                    sig.F{sig.k}=par.Fstar;
                end
                [sig.F{sig.k};par.Fstar]

                
                %sig.THETAhat{sig.k}(:,1)=sig.THETAhat{sig.k-1}(:,end);
                
            end
            %% Storage previous signals
            %sig.xold=sig.x;
            %sig.uold=sig.u;
            %sig.yold=sig.y;
            sig.Lold=sig.L;
            sig.rold=sig.r;
            sig.Lvecold=sig.Lvec;
        end
        
        function [sig]=controlRLtype2(par,sig,Td,td,N,h)
            %% RL Signals at k   
            % Compute the Reward at k
            sig.r=-sig.tildez'*par.Qa*sig.tildez-sig.tildeu'*par.R*sig.tildeu;

            % Compute L at k
            sig.L=[sig.tildez;sig.tildeu];
            % Compute vec-Signal at k 
            sig.Lvec=Func.Fromx2xvec(sig.L);
            
            
            % Just for Test
            sig.TH=-sig.L'*sig.Hhat*sig.L; 
            %% Using Signals at k-1
            if (td>0)
                %% Compute vec-Signal at k-1 using signal at k 
                sig.phiold=sig.Lvecold-par.g*sig.Lvec;
                
                
                % Just for Test: Compute Signal at k-1
                sig.THold=-sig.Lold'*sig.Hhat*sig.Lold;

                % Just for Test: Compute H-Signals at k-1 using signal at k
                sig.THrold=sig.THold-par.g*sig.TH;
                sig.eHr=sig.rold-sig.THrold;

                % Just for Test: Compute vec-Signals at k-1 using signal at k
                sig.TVecrold=sig.phiold'*Func.FromPtoTHETA(sig.Hhat);
                sig.eVecr=sig.rold-sig.TVecrold;
               
                
                

                sig.buff2=[sig.buff2;Td sig.eHr sig.eVecr];
                %% THETA Estimation (via kp) 
                %% BATCH
                % -------------------------
                % kp-BATCH
                % -------------------------
                sig.buffBATCH=[sig.buffBATCH;Td sig.rold sig.phiold'];

            end
            %% Update Batch Control
            if (sig.i<N-1)       
                sig.i=sig.i+1;
            else
                %% H Estimation and Gain Upadate
                % -------------------------
                % kp-Batch
                % -------------------------
                sig.TdBATCH{sig.k}=sig.buffBATCH(:,1);
                sig.rBATCH{sig.k}=sig.buffBATCH(:,2);
                sig.phiBATCH{sig.k}=sig.buffBATCH(:,3:end);
                sig.veckp=[0.001 0.5 1 1.3 1.5 1.7 2 10];

                for count=1:length(sig.veckp)
                   sig.Hhat=Func.H(par,h,sig.veckp(count),sig.F{sig.k});
                   sig.THETA=Func.FromPtoTHETA(sig.Hhat);
                   sig.erroBATCH(count)=norm(sig.rBATCH{sig.k}-sig.phiBATCH{sig.k}*sig.THETA);
                end
                [aux1,minind]=min(sig.erroBATCH);
                sig.Hhat=Func.H(par,h,sig.veckp(minind),sig.F{sig.k});
                
                kk=sig.veckp(minind)
                 %% Next Window Data and Gain Update
                sig.i=1;
                sig.k=sig.k+1;
                if (par.FLAGupdateFGAIN)
                    sig.F{sig.k}=inv(sig.Hhat(par.na+1,par.na+1))*sig.Hhat(par.na+1,1:end-1);
                else
                    sig.F{sig.k}=par.Fstar;
                end
                %[sig.F{sig.k};par.Fstar]
                
            end
            %% Storage previous signals
            %sig.xold=sig.x;
            %sig.uold=sig.u;
            %sig.yold=sig.y;
            sig.Lold=sig.L;
            sig.rold=sig.r;
            sig.Lvecold=sig.Lvec;
        end
        
        
        function [sig]=controlRL(par,sig,Td,td,N,h)
            %% RL Signals at k   
            % Compute the Reward at k
            sig.r=-sig.tildez'*par.Qa*sig.tildez-sig.tildeu'*par.R*sig.tildeu;

            % Compute L at k
            sig.L=[sig.tildez;sig.tildeu];
            % Compute vec-Signal at k 
            sig.Lvec=Func.Fromx2xvec(sig.L);
            
            
            % Just for Test
            sig.TH=-sig.L'*sig.Hhat*sig.L; 
            %% Using Signals at k-1
            if (td>0)
                %% Compute vec-Signal at k-1 using signal at k 
                sig.phiold=sig.Lvecold-par.g*sig.Lvec;
                
                
                % Just for Test: Compute Signal at k-1
                sig.THold=-sig.Lold'*sig.Hhat*sig.Lold;

                % Just for Test: Compute H-Signals at k-1 using signal at k
                sig.THrold=sig.THold-par.g*sig.TH;
                sig.eHr=sig.rold-sig.THrold;

                % Just for Test: Compute vec-Signals at k-1 using signal at k
                sig.TVecrold=sig.phiold'*Func.FromPtoTHETA(sig.Hhat);
                sig.eVecr=sig.rold-sig.TVecrold;
               
                %aux1=sig.eVecr

                sig.buff2=[sig.buff2;Td sig.eHr sig.eVecr];
                %% THETA Estimation (via RLS or kp) or BATCH Collection
                switch sig.FlagHestimationType
                   case 1
                        %% RLS
                        % -------------------------
                        % RLS
                        % -------------------------
                        sig.erls{sig.k}(sig.i+1)=sig.rold-sig.phiold'*sig.THETAhat{sig.k}(:,sig.i);

                        sig.NormFactor=(1+sig.phiold'*sig.Prls{sig.k}{sig.i}*sig.phiold);
                        %sig.NormFactor=1;
                        %sig.INTgain=sig.Prls{sig.k}{sig.i}*sig.phiold/sig.NormFactor;
                        %sig.GAINmean=mean(sig.INTgain,1)';

                        sig.THETAin=(sig.Prls{sig.k}{sig.i}*sig.phiold*sig.erls{sig.k}(sig.i+1))/sig.NormFactor;
                        sig.Pin=(sig.Prls{sig.k}{sig.i}*sig.phiold*sig.phiold'*sig.Prls{sig.k}{sig.i})/sig.NormFactor;

                        % Update RLS parameter
                        sig.THETAhat{sig.k}(:,sig.i+1)=sig.THETAhat{sig.k}(:,sig.i)+sig.THETAin;
                        %THETAhat{sig.k}(:,sig.i+1)=THETAhat{sig.k}(:,sig.i)+GAINmean*erls{sig.k}(sig.i+1);
                        sig.Prls{sig.k}{sig.i+1}=sig.Prls{sig.k}{sig.i}-sig.Pin;                        
                   case 2
                        %% BATCH
                        % -------------------------
                        % kp-BATCH
                        % -------------------------
                        sig.buffBATCH=[sig.buffBATCH;Td sig.rold sig.phiold'];
                   case 3
                        %% kp-Windown
                        % -------------------------
                        % kp-Windown
                        % -------------------------
                        
                        sig.er=sig.rold-sig.phiold'*sig.THETAhat{sig.k}(:,sig.i);
                        
                        %aux2=sig.er
                        sig.buff3=[sig.buff3;Td sig.er sig.ukp];
                
                        
                        sig.ukp=sig.ukp+par.ki*h*sig.eHr;
                        %sig.ukp=sig.ukp+par.ki*h*sig.er;
                        
                        %sig.Hhat=Func.H(h,sig.ukp,sig.F{sig.k},par.np,par.nm,par.Am,par.g,par.Qa,par.R,par.na);
                        sig.Hhat=Func.H(par,h,sig.ukp,sig.F{sig.k});
            
                        sig.THETAhat{sig.k}(:,sig.i+1)=Func.FromPtoTHETA(sig.Hhat);
                        
                        
                   case 4
                        %% kp-Online
                        sig.er=sig.rold-sig.phiold'*sig.THETAhat{sig.k}(:,sig.i);
                        
                        sig.buff3=[sig.buff3;Td sig.er sig.ukp];
                
                        sig.ukp=sig.ukp+par.ki*h*sig.er;
                        %sig.Hhat=Func.H(h,sig.ukp,sig.F{td},par.np,par.nm,par.Am,par.g,par.Qa,par.R,par.na);
                        sig.Hhat=Func.H(par,h,sig.ukp,sig.F{td});
                        sig.THETAhat{sig.k}(:,sig.i+1)=Func.FromPtoTHETA(sig.Hhat);
                        
                        %Update Online
                        sig.F{td+1}=inv(sig.Hhat(par.na+1,par.na+1))*sig.Hhat(par.na+1,1:end-1);
                        sig.F{td+1}=par.Fstar;
                end
            end
            %% Update Batch Control
            if (sig.i<N-1)       
                sig.i=sig.i+1;
            else
                %% H Estimation and Gain Upadate
                switch sig.FlagHestimationType
                    case 1
                        %% RLS
                        % -------------------------
                        % RLS
                        % -------------------------
                        sig.Hhat=Func.FromTHETAtoP(sig.THETAhat{sig.k}(:,end),par.na+1);
                        %% Next Window Data and Gain Update
                        sig.i=1;
                        sig.k=sig.k+1;


                        sig.F{sig.k}=inv(sig.Hhat(par.na+1,par.na+1))*sig.Hhat(par.na+1,1:end-1);
                        sig.F{sig.k}=par.Fstar;
                        %[sig.F{sig.k};par.Fstar]

                        % RLS initialization for the next batch
                        sig.THETAhat{sig.k}(:,1)=sig.THETAhat{sig.k-1}(:,end);
                        sig.Prls{sig.k}{1}=par.Prls0;
                   case 2
                        %% BATCH 
                        switch sig.FlagBatchType
                            case 1
                                % -------------------------
                                % kp-Batch
                                % -------------------------
                                sig.TdBATCH=sig.buffBATCH(:,1);
                                sig.rBATCH=sig.buffBATCH(:,2);
                                sig.phiBATCH=sig.buffBATCH(:,3:end);
                                sig.veckp=[0.001 0.5 1 1.3 1.5 1.7 2 10];

                                for count=1:length(sig.veckp)
                                   %sig.Hhat=Func.H(h,sig.veckp(count),sig.F{sig.k},par.np,par.nm,par.Am,par.g,par.Qa,par.R,par.na);
                                   sig.Hhat=Func.H(par,h,sig.veckp(count),sig.F{sig.k});
                                   sig.THETA=Func.FromPtoTHETA(sig.Hhat);
                                   sig.erroBATCH(count)=norm(sig.rBATCH-sig.phiBATCH*sig.THETA);
                                end
                                [aux1,minind]=min(sig.erroBATCH);
                                sig.Hhat=Func.H(par,h,sig.veckp(minind),sig.F{sig.k});
                                %sig.Hhat=Func.H(h,sig.veckp(minind),sig.F{sig.k},par.np,par.nm,par.Am,par.g,par.Qa,par.R,par.na);
                                %% Next Window Data and Gain Update
                                sig.i=1;
                                sig.k=sig.k+1;

                                sig.F{sig.k}=inv(sig.Hhat(par.na+1,par.na+1))*sig.Hhat(par.na+1,1:end-1);
                                sig.F{sig.k}=par.Fstar;
                                %[sig.F{sig.k};par.Fstar]
                            case 2
                                % -------------------------
                                % RLS-BATCH
                                % -------------------------
                                sig.TdBATCH=sig.buffBATCH(:,1);
                                sig.rBATCH=sig.buffBATCH(:,2);
                                sig.phiBATCH=sig.buffBATCH(:,3:end);
                                sig.THETAhat{sig.k}=sig.phiBATCH\sig.rBATCH;
                                sig.Hhat=Func.FromTHETAtoP(sig.THETAhat{sig.k},par.na+1);

                                %% Next Window Data and Gain Update
                                sig.i=1;
                                sig.k=sig.k+1;


                                sig.F{sig.k}=inv(sig.Hhat(par.na+1,par.na+1))*sig.Hhat(par.na+1,1:end-1);
                                sig.F{sig.k}=par.Fstar;
                                %[sig.F{sig.k};par.Fstar]
                        end
                   case 3
                        %% kp-Windown
                        % -------------------------
                        % kp-Windown
                        % -------------------------
                        %% Next Window Data and Gain Update
                        sig.i=1;
                        sig.k=sig.k+1;

                        sig.F{sig.k}=inv(sig.Hhat(par.na+1,par.na+1))*sig.Hhat(par.na+1,1:end-1);
                        sig.F{sig.k}=par.Fstar;
                        [sig.F{sig.k};par.Fstar]

                        sig.THETAhat{sig.k}(:,1)=sig.THETAhat{sig.k-1}(:,end);
                   case 4
                        %% kp-Online
                        %% Next Window Data
                        sig.i=1;
                        sig.k=sig.k+1;
                        %[sig.F{sig.k};par.Fstar]

                        sig.THETAhat{sig.k}(:,1)=sig.THETAhat{sig.k-1}(:,end);

                end
            end
            %% Storage previous signals
            %sig.xold=sig.x;
            %sig.uold=sig.u;
            %sig.yold=sig.y;
            sig.Lold=sig.L;
            sig.rold=sig.r;
            sig.Lvecold=sig.Lvec;
            
        end
        
            
        
        %% Adaptative Control for the yDOF
        function [sig]=AdaptiveControl(par,sig)
            sig.ua=sig.theta'*sig.omega;
            sig.util=sig.ua-sig.thetastar'*sig.omega;
            
            NormTheta=norm(sig.theta);
            
            %for i=1:length(sig.theta)
                mueq=-par.gamma*sig.sigma*sig.ua/(NormTheta^2);
                %mueq=-par.Gamma(i)*sig.sigma*sig.ua/(NormTheta^2);
                if (NormTheta<sig.Mtheta) || (mueq<0)
                    sig.mu=0;
                end
                if (NormTheta>=sig.Mtheta) && (mueq>=0)
                    sig.mu=mueq;
                end
            %end
        end
        
        %---------------------------------------------------
        % y-DOF - Projetado Para Planta Continua
        %---------------------------------------------------
        function [sig,par]=yDOFinitROBUSTandADAPITIVE(par,sig)
            % Log Data
            sig.buff=[];

            % Plant
            par.Ac=[0 1;0 -1.5];par.Bc=[0 1.5]';par.Cc=[1 0];par.Dc=0; 
            par.ap=-par.Ac(2,2);
            par.kp=par.Bc(2,1);

            par.apn=par.ap*1.2;
            par.kpn=par.kp*1.2;

            % Adaptive Control 
            par.l0=0.01;
            par.gamma=10/4; %0.15
            par.Gamma=[2 1 1 1]*par.gamma;
            par.am=1;
            par.km=1;
            %par.thetastar=[-(par.l0-par.ap)/par.kp;1/par.kp];
            %par.thetastar=[par.km/par.kp; -(par.am/par.kp+(par.l0-par.ap)/par.kp); par.l0*(par.l0-par.ap)/par.kp];

            par.CASEadapt=2;

            switch par.CASEadapt
                case 1
                    par.thetastar=[-par.l0/par.kp;1/par.kp];
                case 2
                    par.thetastar=[-par.l0/par.kp;1/par.kp];
                case 3
                    par.thetastar=[1/par.kp];
                case 4
                    par.thetastar=[];
            end

            par.Mtheta=norm(par.thetastar)*1.05;

            % Robust Controle
            par.k=1;
            par.rho=0;
            par.delta=0.1;


            par.FLAG_DIST=1;

            par.c1=5;par.c2=3;
            par.c3=3*0.1571/3;par.c4=10;
            par.Am=1/2/2;
            par.Tm=10*3;

            par.RAMPA=1.4*2;

            % Initial Contidions
            if (par.FLAG_DIST)
                sig.theta=[20*par.thetastar(1);2.1*par.thetastar(2);0];
                sig.thetastar=[par.thetastar;0.5];
            else
                sig.theta=[20*par.thetastar(1);2.1*par.thetastar(2)];
                sig.thetastar=[par.thetastar];
            end

            % Filtering Ref
            par.tauf=2;
            par.Af=[0 1;-1/par.tauf/par.tauf -2];par.Bf=[0 1/par.tauf/par.tauf]';
            sig.xf=[0;0];
            sig.pmf=0;
            %sig.xc=[0 par.RAMPA*0]';
        end
    
        function [sig]=yDOFcontrolROBUSTandADAPITIVE(par,sig,h,Td)
            %% Reference Signals
            
            % -------------------------------------------------------
            % Low Frequency Reference Signal
            % -------------------------------------------------------
            sig.vm=Func.VelProfile(Td);
            sig.vmf=sig.xf(1);
            sig.amf=sig.xf(2);
            
            sig.ym1=sig.pmf;
            sig.dym1=sig.vmf;
            sig.ddym1=sig.amf;
            
            %sig.ym1=par.RAMPA*Td;
            %sig.dym1=par.RAMPA;
            %sig.ddym1=0;
            % -------------------------------------------------------
            sigmam1=sig.dym1+par.l0*sig.ym1;
            dsigmam1=sig.ddym1+par.l0*sig.dym1;
            r1=(dsigmam1+par.am*sigmam1)/par.km;

            % -------------------------------------------------------
            % High Frequency Reference Signal
            % -------------------------------------------------------
            c1=par.c1;c2=par.c2;
            c3=par.c3;c4=par.c4;
            Am=par.Am;Tm=par.Tm;    
            
            sig.ym2=((c1-c2)*sin(c3*Td)-c4*sin(((c1-c2)*c3/c2)*Td))+Am*sin(2*pi/Tm*Td);
            sig.dym2=((c1-c2)*c3*cos(c3*Td)-c4*((c1-c2)*c3/c2)*cos(((c1-c2)*c3/c2)*Td))+Am*(2*pi/Tm)*cos(2*pi/Tm*Td);
            sig.ddym2=(-(c3^2)*(c1-c2)*sin(c3*Td)+(((c1-c2)*c3/c2)^2)*c4*sin(((c1-c2)*c3/c2)*Td))-Am*(2*pi/Tm)*(2*pi/Tm)*sin(2*pi/Tm*Td);
            % -------------------------------------------------------
            sigmam2=sig.dym2+par.l0*sig.ym2;
            dsigmam2=sig.ddym2+par.l0*sig.dym2;
            r2=(dsigmam2+par.am*sigmam2)/par.km;
            % -------------------------------------------------------

            % -------------------------------------------------------
            % Composed Reference Signal
            % -------------------------------------------------------
            sig.ym=sig.ym1+sig.ym2;
            sig.dym=sig.dym1+sig.dym2;
            sig.ddym=sig.ddym1+sig.ddym2;

            sig.sigmam=sig.dym+par.l0*sig.ym;
            sig.dsigmam=sig.ddym+par.l0*sig.dym;
            r=(sig.dsigmam+par.am*sig.sigmam)/par.km;



            %% Plant Signals
            sig.y=sig.x(1);sig.dy=sig.x(2);
            sig.sigmay=sig.dy+par.l0*sig.y;
            %% Error
            sig.sigma=sig.sigmay-sig.sigmam;
            sig.e=sig.y-sig.ym;
            
            %% Disturbance
            if (par.FLAG_DIST)
                %sig.d=1*(-0.5*sin(2*pi/60/4*Td)-0.5);
                sig.thetastar=[par.thetastar;-sig.d];
                sig.Mtheta=norm(sig.thetastar)*1.05*2;
                %sig.Mtheta=par.Mtheta;

                switch par.CASEadapt
                    case 1
                        sig.omega=[sig.dy;sig.dsigmam;1];
                    case 2
                        sig.omega=[sig.dy-sig.dym;sig.ddym;1];
                    case 3
                        sig.omega=[sig.ddym;1];
                    case 4
                        sig.omega=[1];
                end
            else
                %sig.d=0;
                sig.thetastar=par.thetastar;
                sig.Mtheta=par.Mtheta;
                switch par.CASEadapt
                    case 1
                        sig.omega=[sig.dy;sig.dsigmam];
                    case 2
                        sig.omega=[sig.dy-sig.dym;sig.ddym];
                    case 3
                        sig.omega=[sig.ddym];
                end
            end

            %% Controlller 
            % -----------------------------------------------------------    
            % Adaptive Control
            % -----------------------------------------------------------    
            [sig]=Func.AdaptiveControl(par,sig);
            % -----------------------------------------------------------    
            % Robust Control
            % -----------------------------------------------------------    
            sig.us=-par.k*sig.sigma-par.rho*sign(sig.sigma);
            sig.ussmooth=-par.k*sig.sigma-par.rho*sig.sigma/(abs(sig.sigma)+par.delta);

            % -----------------------------------------------------------    
            % Control Law
            % -----------------------------------------------------------    
            sig.u=sig.ua+sig.us+sig.dy;
            %sig.u=sig.ua+sig.ussmooth;
            %sig.u=sig.ua;
            %sig.u=sig.ua+(sig.ddym1+par.apn*sig.dym1)/par.kpn;
            %sig.u=sig.ussmooth;   

            %sig.u=Func.Saturation(sig.u,-8,8);

            %% Log
            buffREF=[Td sig.vm sig.ym1 sig.dym1 sig.ddym1 sig.ym2 sig.dym2 sig.ddym2 sig.ym sig.dym sig.ddym];
            buffPLANT=[sig.u sig.x' sig.sigmay];
            buffROBUST=[sig.sigma sig.e sig.us];
            buffADAPT=[sig.mu sig.util sig.ua sig.theta' sig.thetastar'];
            %buffDIST=[sig.d -sig.dsigmam/par.kp (par.l0/par.kp)*sig.dy-sig.dsigmam/par.kp (par.l0/par.kp)*(sig.dy-sig.dym) -sig.ddym/par.kp];
                        
            sig.buff=[sig.buff;buffREF buffPLANT buffADAPT];
            %% Update Adaptive States
            for i=1:length(sig.theta)
                sig.theta(i)=sig.theta(i)+h*(-sig.mu*sig.theta(i)-par.Gamma(i)*sig.omega(i)*sig.sigma);
            end
            % ---------------------------------------------------------------------------

            %% Update Filter Ref States
            sig.xf = sig.xf + h*Func.VectorFieldLinearSystem(sig.xf,sig.vm,par.Af,par.Bf,0);
            sig.pmf=sig.pmf+h*sig.vmf;
        end
        %---------------------------------------------------
    
        %% Robust Control for the zDOF and yawDOF
        
        %---------------------------------------------------
        % z-DOF - Projetado Para Planta Continua
        %---------------------------------------------------
        function [sig,par]=zDOFinitROBUST(par,sig)
            % Log Data
            sig.buff=[];

            % Plant
            par.Ac=[0 1;0 -4];par.Bc=[0 4]';par.Cc=[1 0];par.Dc=0; 
            par.ap=-par.Ac(2,2);
            par.kp=par.Bc(2,1);

            par.apn=par.ap*1.2;
            par.kpn=par.kp*1.2;

            % Adaptive Control 
            par.l0=0.01;
            par.am=1;
            par.km=1;
            % Robust Controle
            par.k=1*4;
            par.rho=0;
            par.delta=0.1;
            
            par.Am=5;
            par.Tm=60*4;

        end
    
        function [sig]=zDOFcontrolROBUST(par,sig,h,Td)
            %% Reference Signals
            
            sig.vm=0;
            % -------------------------------------------------------
            % Low Frequency Reference Signal
            % -------------------------------------------------------
            sig.ym1=0;
            sig.dym1=0;
            sig.ddym1=0;
            
            % -------------------------------------------------------
            sigmam1=sig.dym1+par.l0*sig.ym1;
            dsigmam1=sig.ddym1+par.l0*sig.dym1;
            r1=(dsigmam1+par.am*sigmam1)/par.km;

            % -------------------------------------------------------
            % High Frequency Reference Signal
            % -------------------------------------------------------
            Am=par.Am;Tm=par.Tm;    
            
            sig.ym2=Am*sin(2*pi/Tm*Td)+8;
            sig.dym2=Am*(2*pi/Tm)*cos(2*pi/Tm*Td);
            sig.ddym2=-Am*(2*pi/Tm)*(2*pi/Tm)*sin(2*pi/Tm*Td);
            % -------------------------------------------------------
            sigmam2=sig.dym2+par.l0*sig.ym2;
            dsigmam2=sig.ddym2+par.l0*sig.dym2;
            r2=(dsigmam2+par.am*sigmam2)/par.km;
            % -------------------------------------------------------

            % -------------------------------------------------------
            % Composed Reference Signal
            % -------------------------------------------------------
            sig.ym=sig.ym1+sig.ym2;
            sig.dym=sig.dym1+sig.dym2;
            sig.ddym=sig.ddym1+sig.ddym2;

            sig.sigmam=sig.dym+par.l0*sig.ym;
            sig.dsigmam=sig.ddym+par.l0*sig.dym;
            r=(sig.dsigmam+par.am*sig.sigmam)/par.km;



            %% Plant Signals
            sig.y=sig.x(1);sig.dy=sig.x(2);
            sig.sigmay=sig.dy+par.l0*sig.y;
            %% Error
            sig.sigma=sig.sigmay-sig.sigmam;
            sig.e=sig.y-sig.ym;
            
            %% Controlller 
            % -----------------------------------------------------------    
            % Robust Control
            % -----------------------------------------------------------    
            sig.us=-par.k*sig.sigma-par.rho*sign(sig.sigma);
            sig.ussmooth=-par.k*sig.sigma-par.rho*sig.sigma/(abs(sig.sigma)+par.delta);

            % -----------------------------------------------------------    
            % Control Law
            % -----------------------------------------------------------    
            sig.u=sig.us+sig.dy;%-(par.l0/par.kp)*sig.dy+(1/par.kp)*sig.dsigmam;
            %sig.u=Func.Saturation(sig.u,-8,8);

            %% Log
            buffREF=[Td sig.vm sig.ym1 sig.dym1 sig.ddym1 sig.ym2 sig.dym2 sig.ddym2 sig.ym sig.dym sig.ddym];
            buffPLANT=[sig.u sig.x' sig.sigmay];
            buffROBUST=[sig.sigma sig.e sig.us];
                        
            sig.buff=[sig.buff;buffREF buffPLANT buffROBUST];
            
        end
        %---------------------------------------------------
        %---------------------------------------------------
        % yaw-DOF - Projetado Para Planta Continua
        %---------------------------------------------------
        function [sig,par]=yawDOFinitROBUST(par,sig)
            % Log Data
            sig.buff=[];

            % Plant
            par.Ac=[0 1;0 -1];par.Bc=[0 1]';par.Cc=[1 0];par.Dc=0; 
            par.ap=-par.Ac(2,2);
            par.kp=par.Bc(2,1);

            par.apn=par.ap*1.2;
            par.kpn=par.kp*1.2;

            % Adaptive Control 
            par.l0=0.01;
            par.am=1;
            par.km=1;
            % Robust Controle
            par.k=1*4;
            par.rho=0;
            par.delta=0.1;
            
            par.Am=45*pi/180*0;
            par.Tm=60*4;

        end
    
        function [sig]=yawDOFcontrolROBUST(par,sig,h,Td)
            %% Reference Signals
            
            sig.vm=0;
            % -------------------------------------------------------
            % Low Frequency Reference Signal
            % -------------------------------------------------------
            sig.ym1=0;
            sig.dym1=0;
            sig.ddym1=0;
            
            % -------------------------------------------------------
            sigmam1=sig.dym1+par.l0*sig.ym1;
            dsigmam1=sig.ddym1+par.l0*sig.dym1;
            r1=(dsigmam1+par.am*sigmam1)/par.km;

            % -------------------------------------------------------
            % High Frequency Reference Signal
            % -------------------------------------------------------
            Am=par.Am;Tm=par.Tm;    
            
            sig.ym2=Am*sin(2*pi/Tm*Td)+45*pi/180;
            sig.dym2=Am*(2*pi/Tm)*cos(2*pi/Tm*Td);
            sig.ddym2=-Am*(2*pi/Tm)*(2*pi/Tm)*sin(2*pi/Tm*Td);
            % -------------------------------------------------------
            sigmam2=sig.dym2+par.l0*sig.ym2;
            dsigmam2=sig.ddym2+par.l0*sig.dym2;
            r2=(dsigmam2+par.am*sigmam2)/par.km;
            % -------------------------------------------------------

            % -------------------------------------------------------
            % Composed Reference Signal
            % -------------------------------------------------------
            sig.ym=sig.ym1+sig.ym2;
            sig.dym=sig.dym1+sig.dym2;
            sig.ddym=sig.ddym1+sig.ddym2;

            sig.sigmam=sig.dym+par.l0*sig.ym;
            sig.dsigmam=sig.ddym+par.l0*sig.dym;
            r=(sig.dsigmam+par.am*sig.sigmam)/par.km;



            %% Plant Signals
            sig.y=sig.x(1);sig.dy=sig.x(2);
            sig.sigmay=sig.dy+par.l0*sig.y;
            %% Error
            sig.sigma=sig.sigmay-sig.sigmam;
            sig.e=sig.y-sig.ym;
            
            %% Controlller 
            % -----------------------------------------------------------    
            % Robust Control
            % -----------------------------------------------------------    
            sig.us=-par.k*sig.sigma-par.rho*sign(sig.sigma);
            sig.ussmooth=-par.k*sig.sigma-par.rho*sig.sigma/(abs(sig.sigma)+par.delta);

            % -----------------------------------------------------------    
            % Control Law
            % -----------------------------------------------------------    
            sig.u=sig.us+sig.dy;%-(par.l0/par.kp)*sig.dy+(1/par.kp)*sig.dsigmam;
            %sig.u=Func.Saturation(sig.u,-8,8);

            %% Log
            buffREF=[Td sig.vm sig.ym1 sig.dym1 sig.ddym1 sig.ym2 sig.dym2 sig.ddym2 sig.ym sig.dym sig.ddym];
            buffPLANT=[sig.u sig.x' sig.sigmay];
            buffROBUST=[sig.sigma sig.e sig.us];
                        
            sig.buff=[sig.buff;buffREF buffPLANT buffROBUST];
            
        end
        %---------------------------------------------------
        
        %% Auxiliary Functions
        function [Am,Cm,nm,xm0] = ParRef(SimbolicLaplaceFunction,h)
            S=collect(laplace(SimbolicLaplaceFunction));
            [nS,dS]=numden(S);
            num=eval(coeffs(nS,'All'));
            den=eval(coeffs(dS,'All'));
            [Amc,Bmc,Cmc,Dmc]=tf2ss(num,den);
            [Vm,Em]=eig(Amc);
            invVm=inv(Vm);

            Am=expm(Amc*h);Cm=Cmc;
            xm0=Bmc;

            %Am=-1;Cm=1;
            %xm0=1;

            nm=max(size(Am));
        end
        
        function [xvec]=Fromx2xvec(x)
            n=length(x);
            xvec=[(x.^2)'];

            for i=1:n-1
                for j=i+1:n
                    xvec=[xvec x(i)*x(j)];
                end
            end
            xvec=-xvec';
        end
        
        function [THETA]=FromPtoTHETA(P)
            % THETA correspond to the matrix P of order nXn
            n=max(size(P));

            THETA=[];
            N=n*(n+1)/2;

            indx=[];
            for i=1:n
                indx=[indx; [i i]];
            end

            for i=1:n-1
                for j=i+1:n
                    indx=[indx; [i j]];
                end
            end

            for i=1:n
                THETA(i)=P(indx(i,1),indx(i,2));
            end
            for i=n+1:N
                THETA(i)=2*P(indx(i,1),indx(i,2));
            end

            THETA=THETA';
        end
        
        function Pout=FromTHETAtoP(THETA,n)
            % THETA correspond to the submatrix P of order nXn

            P=[];
            N=n*(n+1)/2;

            indx=[];
            for i=1:n
                indx=[indx; [i i]];
            end

            for i=1:n-1
                for j=i+1:n
                    indx=[indx; [i j]];
                end
            end


            k=1;Pout1=[];Pout2=[];Pout=[];
            for i=1:n
                Pout1(indx(i,1),indx(i,2))=THETA(k);
                Pout2(indx(i,1),indx(i,2))=0;
                k=k+1;
            end
            for i=n+1:N
                Pout2(indx(i,1),indx(i,2))=THETA(k)/2;k=k+1;
            end

            Pout=Pout1+Pout2+Pout2';
        end
        
        function [usat]=Saturation(u,m,M)
            if (u>M) usat=M;
            else
                if (u<m) usat=m;
                else
                    usat=u;
                end
            end
        end
        
        function [usat]=LinearZone(u,M,epsilon)
            if (u>epsilon) 
                usat=M;
            else
                if (u<-epsilon) 
                    usat=-M;
                else
                    usat=(M/epsilon)*u;
                end
            end
        end
                
        function out = VectorFieldLinearSystem(x,u,A,B,d)
            out=(A*x+B*(u+d));
        end

        function out = VelProfile(t)
           
            DELTA=1.5*60;
            
            T1=0.5*60+DELTA;
            T2=1.0*60+DELTA;
            T3=4*60+DELTA;
            T4=4.5*60+DELTA;
            Vmax=3;
            a1=(0-Vmax)/(T1-T2);
            b1=-a1*T1;
            
            a2=(0-Vmax)/(T4-T3);
            b2=-a2*T4;
            
            if (t<T1) 
                out=0;
            else
                if (t<T2) 
                    out=a1*t+b1;
                else
                    if (t<T3) 
                        out=Vmax;
                    else
                        if (t<T4)
                            out=a2*t+b2;
                        else
                            out=0;
                        end
                    end
                end
            end
            
            
            
        end

        
    end
end

