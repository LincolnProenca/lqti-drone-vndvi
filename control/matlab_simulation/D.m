classdef D
    methods(Static)
        function [sig]=DRONEcontrol(par,sig,h)
            %% DRONE - Compute the Inner Control --> [fctrl;Mctrl]
            [sig]=D.InnerControlDOFz(par,sig,h);
            [sig]=D.InnerControlDOFyaw(par,sig,h);
            [sig]=D.InnerControlDOFxy(par,sig,h);
            [sig]=D.InnerControlRefsRollPitch(par,sig);
            %sig.refspitch=0.5;
            [sig]=D.InnerControlDOFpitch(par,sig);
            %sig.refsroll=0;
            [sig]=D.InnerControlDOFroll(par,sig);
            %% DRONE - Propelers - Decoupling Matrix
            [sig]=D.DecouplingMatrix(par,sig);
            %% DRONE - Drag Estimation
            %[sig]=D.DragEstimation(par,sig,sigxDOF,sigyDOF,h);
            %% DRONE - Log
            %sig.buff=[sig.buff;sig.refspitch sig.spitch sig.refsroll sig.sroll sig.Fictrl' sig.Fdrag' sig.Fdraghat' sig.vw' sig.vr' sig.vwAnemometer'];
            sig.buff=[sig.buff;sig.refspitch sig.spitch sig.refsroll sig.sroll sig.Fictrl' sig.Fdrag' sig.vw' sig.vr' sig.vwAnemometer'];

        end
        
        function [sig]=DRONEplant(par,sig,windX,windY,windZ,tc,Tc,hc)
            %% DRONE - Wind and Drag
            sig.vwAnemometer=[windX(tc);windY(tc);windZ(tc)];
            if (Tc<=0 && par.FLAG_wind)
                sig.vw=[0;0;0];
            else
                sig.vw=1*[windX(tc);windY(tc);windZ(tc)];
            end
            [sig]=D.DragEffects(par,sig);
            %% DRONE - Update Equivalente External Disturbance d - (For Comparison)
            [sig]=D.UpdateEquivalentInputDisturbance(par,sig,hc);
            %% DRONE - Update States
            [sig]=D.UpdateNonLinearPlantStates(par,sig,hc);
            %[sig]=D.UpdateNonLinearPlantRPYStates(par,sig,hc);
            %% Drone Full State xp --> DOFs State xc
            [sig]=D.droneStates2dofStates(sig);
        end
        
        %% Read DRONE states
        function [roll,pitch,yaw]=GetRPY(R)
            eul=rotm2eul(R,'ZYX')'; 
            yaw=eul(1);pitch=eul(2);roll=eul(3);
        end
        function [droll,dpitch,dyaw]=GetRPYderivatives(roll,pitch,Omega)
            Jacob1c=[cos(pitch);0;0];
            Jacob2c=[sin(roll).*sin(pitch);cos(roll).*cos(pitch);sin(roll)];
            Jacob3c=[cos(roll).*sin(pitch);-sin(roll).*cos(pitch);cos(roll)];
            aux=Jacob1c.*Omega(1)+Jacob2c.*Omega(2)+Jacob3c.*Omega(3);

            % Angular Velocity (Euler)
            deul=aux./cos(pitch);
            dyaw=deul(3);
            dpitch=deul(2);
            droll=deul(1);
        end
        function [sig]=droneStates2dofStates(sig)
            sig.q=sig.xp(7:10);
            sig.R=quat2rotm(sig.q');
            sig.Omega=sig.xp(11:13);
            [sig.roll,sig.pitch,sig.yaw]=D.GetRPY(sig.R);
            [sig.droll,sig.dpitch,sig.dyaw]=D.GetRPYderivatives(sig.roll,sig.pitch,sig.Omega);

            sig.v=sig.xp(4:6);
            sig.dx=sig.v(1);
            sig.dy=sig.v(2);
            sig.dz=sig.v(3);
            
            
            sig.syaw=sin(sig.yaw);sig.cyaw=cos(sig.yaw);
            sig.sroll=sin(sig.roll);sig.croll=cos(sig.roll);
            sig.spitch=sin(sig.pitch);sig.cpitch=cos(sig.pitch);

            sig.Ryaw=[sig.cyaw -sig.syaw;sig.syaw sig.cyaw];
            
            sig.xDOFxc=[sig.xp(1);sig.xp(4)];% px
            sig.yDOFxc=[sig.xp(2);sig.xp(5)];% py
            sig.zDOFxc=[sig.xp(3);sig.xp(6)];% pz
            sig.yawDOFxc=[sig.yaw;sig.dyaw];% yaw
            
        end
        
        %% Inner Controller
        function [sig]=InnerControlDOFz(par,sig,h)
            % ##########################################################
            % z
            % ddz= Uz
            % ##########################################################
            e=sig.uz-sig.dz;
            %Uz=par.InPID.kd(3)*e+par.InPID.ki(3)*sig.xINNERctrl(3);
            Uz=par.InPID.kd(3)*e+par.InPID.ki(3)*sig.intz;
            if (sig.croll==0) disp('Error: croll=0')
            end
            if (sig.cpitch==0) disp('Error: cpitch=0')
            end
            sig.fctrl=(Uz+par.g)*par.UAV.M./(sig.croll.*sig.cpitch);
            % update
            sig.intz=sig.intz+h*e;  
            
        end
        
        function [sig]=InnerControlDOFyaw(par,sig,h)
            % ##########################################################
            % Yaw
            % ##########################################################
            Jx=par.UAV.J(1,1);Jy=par.UAV.J(2,2);Jz=par.UAV.J(3,3);
            
            Omegax=sig.Omega(1);Omegay=sig.Omega(2);
            e=sig.uyaw-sig.dyaw;
            %Uyaw=par.InPID.kd(4)*e+par.InPID.ki(4)*sig.xINNERctrl(4);
            Uyaw=par.InPID.kd(4)*e+par.InPID.ki(4)*sig.intyaw;
            sig.Myaw=Jz*Uyaw-sig.dpitch.*sig.droll*(Jx-Jy)+(Jy-Jx)*Omegax.*Omegay;
            % update
            sig.intyaw=sig.intyaw+h*e;  
        end
        
        function [sig]=InnerControlDOFpitch(par,sig)
            % ##########################################################
            % Pitch
            % ##########################################################
            Jx=par.UAV.J(1,1);Jy=par.UAV.J(2,2);Jz=par.UAV.J(3,3);
            
            e=sig.refspitch-sig.spitch;
            de=-sig.cpitch.*sig.dpitch;
            Upitch=par.InPID.kp(6)*e+par.InPID.kd(6)*de;
            sig.Mpitch=Jy*(Upitch+sig.spitch.*sig.dpitch.^2)./sig.cpitch-sig.droll.*sig.dyaw*(Jz-Jx);
        end

        function [sig]=InnerControlDOFroll(par,sig)
            % ##########################################################
            % Roll
            % ##########################################################
            Jx=par.UAV.J(1,1);Jy=par.UAV.J(2,2);Jz=par.UAV.J(3,3);
            
            e=sig.refsroll-sig.sroll;
            de=-sig.croll.*sig.droll;
            Uroll=par.InPID.kp(5)*e+par.InPID.kd(5)*de;
            sig.Mroll=Jx*(Uroll+sig.sroll.*sig.droll.^2)./sig.croll-sig.dpitch.*sig.dyaw*(Jy-Jz);
        end
        
        function [sig]=InnerControlDOFxy(par,sig,h)
            % ##########################################################
            % XY part
            % ##########################################################
            % ddx = Ux
            e=sig.ux-sig.dx;
            %Ux=par.InPID.kd(1)*e+par.InPID.ki(1)*sig.xINNERctrl(1);
            Ux=par.InPID.kd(1)*e+par.InPID.ki(1)*sig.intx;
            % update
            sig.intx=sig.intx+h*e;  
            
            % ddy = Uy
            e=sig.uy-sig.dy;
            %Uy=par.InPID.kd(2)*e+par.InPID.ki(2)*sig.xINNERctrl(2);
            Uy=par.InPID.kd(2)*e+par.InPID.ki(2)*sig.inty;
            % 
            % update
            sig.inty=sig.inty+h*e;  
            
            sig.U=[Ux;Uy];
        end
        
        function [sig]=InnerControlRefsRollPitch(par,sig)
            % Ryaw=[sig.cyaw -sig.syaw;sig.syaw sig.cyaw];
            % invRyaw=[sig.cyaw sig.syaw;-sig.syaw sig.cyaw]
            % vaux=invRyaw*sig.U/sig.fctrl*par.UAV.M;
            
            invRyawc1=[sig.cyaw;-sig.syaw];
            invRyawc2=[sig.syaw;sig.cyaw];

            
            if (sig.fctrl==0) disp('Error: fctrl=0')
            end
            vaux=((invRyawc1.*sig.U(1)+invRyawc2.*sig.U(2))./sig.fctrl)*par.UAV.M;

            % if (abs(vaux(1))>=1) 
            %     vd(1)=sign(vaux(1));
            % else
            %     vd(1)=vaux(1);
            % end
            % 
            % if (abs(vaux(2))>=1) 
            %     vd(2)=sign(vaux(2));
            % else
            %     vd(2)=vaux(2);
            % end
            % 

            % SAT (-1,1)
            if (vaux(1)>=1)
                vd(1)=0.9;
            else
                if (vaux(1)<=-1)
                    vd(1)=-0.9;
                else
                    vd(1)=vaux(1);
                end
            end

            % SAT (-1,1)
            if (vaux(2)>=1)
                vd(2)=0.9;
            else
                if (vaux(2)<=-1)
                    vd(2)=-0.9;
                else
                    vd(2)=vaux(2);
                end
            end


            % %Just for open-loop test
            % As=5*pi/180;DC=0;ws=2*pi*[1/400]; 
            % refsroll=(sin(t*ws)*As')+DC;
            % drefsroll=cos(t*ws)*(As.*ws)';
            % ddrefsroll=sin(t*ws)*(-As.*(ws.^2))';
            % refspitch=refsroll;
            % drefspitch=drefsroll;
            % ddrefspitch=ddrefsroll;


            % Assuming that rolld and pitchd belongs to (-pi/2,pi/2)
            % then, cosrolld>0, cospitchd>0.
            sig.refsroll=-vd(2);
            sig.refcroll=sqrt(1-sig.refsroll.^2);
            sig.refspitch=vd(1)./sig.refcroll;
            %drefsroll=0*refsroll;
            %ddrefsroll=0*refsroll;
            %drefspitch=0*refspitch;
            %ddrefspitch=0*refspitch;
        
        end

        
%         function [sig]=UpdateInnerControlStates(sig,h)
%             %% Vector Field
%             dintx=sig.ux-sig.dx;
%             dinty=sig.uy-sig.dy;
%             dintz=sig.uz-sig.dz;
%             dintyaw=sig.uyaw-sig.dyaw;
%             dxINNERctrl=[dintx;dinty;dintz;dintyaw];
%             %% Integration
%             sig.xINNERctrl=sig.xINNERctrl+h*dxINNERctrl;  
%         end
           
        %% Control Allocation    
        function [sig]=SatThrusters(par,sig)
            sig.satFictrl=sig.Fictrl;
            
            absFweight=norm(par.UAV.M*par.g);
            for i=1:length(sig.Fictrl)
                if(sig.Fictrl(i)<=absFweight/10)
                    disp('Thrusters Saturated Below');
                    sig.satFictrl(i)=absFweight/10;
                else
                    if(sig.Fictrl(i)>=absFweight*10)
                        disp('Thrusters Saturated Above');
                        sig.satFictrl(i)=absFweight*10;
                    end
                end
            end
        end
        function [sig]=DecouplingMatrix(par,sig)
            sig.Mctrl=[sig.Mroll;sig.Mpitch;sig.Myaw];
                        
            sig.Fictrl=par.UAV.invCtrAllocation*[sig.fctrl;sig.Mctrl];
            %Fictrl=D.SatThrusters(Fictrl,Config);
            
            % Propellers' Angular Velocity
            sig.dthetaictrl=diag(par.UAV.vsi)*sqrt(abs(sig.Fictrl)/par.UAV.kTi);
            % Check for Negative Thrust
            %for i=1:UAV.nr
            %    if(~isempty(find(Fictrl(i)<=0)))
            %        disp('Fi negative or null')
            %    end
            %end
        end
        function [sig]=CouplingMatrix(par,sig)
            absFi=par.UAV.kTi*sig.dthetaictrl.^2;
            aux=par.UAV.CtrAllocation*absFi;
            sig.f=aux(1);sig.M=aux(2:4);
            %sig.f=sig.fctrl;sig.M=sig.Mctrl; 
        end
        
        %% Plant
        function [sig]=DragEffects(par,sig)
            sig.vr=sig.v-sig.vw;
            
            % Frame
            sig.Fd=-sig.R*par.UAV.KFd*sig.R'*sig.vr*norm(sig.vr);
            sig.taud=zeros(3,1);
            
            
            % Each Propeller
            sig.dthetai=sig.dthetaictrl;
            
            sumFdi=zeros(3,1);
            sumtaudragi=zeros(3,1);
            for i=1:par.UAV.nr  
                Fdi=-par.UAV.KFdi*abs(sig.dthetai(i))*(sig.vr+sig.R*cross(sig.Omega,par.UAV.pbi{i}));
                
                sumFdi=sumFdi+Fdi;
                sumtaudragi=sumtaudragi+cross(par.UAV.pbi{i},sig.R'*Fdi);
            end
            % 
            sig.Fdrag=sumFdi+sig.Fd;
            sig.taudrag=sumtaudragi+sig.taud;
            
            %sig.Fdrag=sig.Fd;
            %sig.Fdrag=zeros(3,1);
            %sig.taudrag=zeros(3,1);
            
            sumdti=sum(sig.dthetai,1);
            taudist=par.UAV.Iz*[sig.Omega(2).*sumdti;-sig.Omega(1).*sumdti;0];
            if (par.FLAG_taudist)
                sig.taudist=taudist;
            else
                sig.taudist=0*taudist;
            end
            
        end
        function [sig]=Forces(par,sig)
            % Other Forces Just for Checking
            sig.Fresult=(-par.UAV.M*par.g*par.e3+sig.R*sig.f*par.e3+sig.Fdrag);
            sig.Fweight=-par.UAV.M*par.g*par.e3;
            sig.Fcontrol=sig.R*sig.f*par.e3;
        end
        function [sig]=UpdateNonLinearPlantStates(par,sig,hc)
            
            %% Coupling Matrix
            [sig]=D.CouplingMatrix(par,sig);
            %absFi=par.UAV.kTi*sig.dthetaictrl.^2;
            %aux=par.UAV.CtrAllocation*absFi;
            %sig.f=aux(1);sig.M=aux(2:4);
            %sig.f=sig.fctrl;sig.M=sig.Mctrl; 
            
            %% Vector Field
            qw=sig.q(1);qv=sig.q(2:4);
            dqw=-qv'*sig.Omega/2;
            dqv=qw*sig.Omega/2+cross(qv,sig.Omega)/2;
            dq=[dqw;dqv];
            dv=(-par.UAV.M*par.g*par.e3+sig.R*sig.f*par.e3+sig.Fdrag)/par.UAV.M;
            dOmega=inv(par.UAV.J)*(-cross(sig.Omega,par.UAV.J*sig.Omega)+sig.M+sig.taudrag+sig.taudist);

            dxp=[sig.v;dv;dq;dOmega];
            %% Integration
            sig.xp=sig.xp+hc*dxp;
        end
        function [sig]=UpdateNonLinearPlantRPYStates(par,sig,hc)
            absFi=par.UAV.kTi*sig.dthetaictrl.^2;
            aux=par.UAV.CtrAllocation*absFi;
            sig.f=aux(1);sig.M=aux(2:4);
            
            sig.f=sig.fctrl;sig.M=sig.Mctrl;  
            
            
            qw=sig.q(1);qv=sig.q(2:4);
            dqw=-qv'*sig.Omega/2;
            dqv=qw*sig.Omega/2+cross(qv,sig.Omega)/2;
            dq=[dqw;dqv];
            %dv=(-par.UAV.M*par.g*par.e3+sig.R*sig.f*par.e3+sig.Fdrag)/par.UAV.M;
            
            Dx=sig.Fdrag(1);
            Dy=sig.Fdrag(2);
            Dz=sig.Fdrag(3);
            
            ddpxy=(sig.Ryaw*[sig.spitch*sig.croll;-sig.sroll]*sig.f+[Dx;Dy])/par.UAV.M;
            %ddpxy=(sig.Ryaw*[sig.refspitch*sig.refcroll;-sig.refsroll]*sig.f+[Dx;Dy])/par.UAV.M;
            ddpz=(-par.UAV.M*par.g+sig.croll*sig.cpitch*sig.f+Dz)/par.UAV.M;
            dv=[ddpxy;ddpz];
            
            
            
            dOmega=inv(par.UAV.J)*(-cross(sig.Omega,par.UAV.J*sig.Omega)+sig.M+sig.taudrag+sig.taudist);

            dxp=[sig.v;dv;dq;dOmega];
            
            sig.xp=sig.xp+hc*dxp;
        end
        
        %% Equivalent Input Disturbance
        function [sig]=UpdateEquivalentInputDisturbance(par,sig,hc)
            %% Vector Field
            dxf=par.Af*sig.xf+par.Bf*(sig.Fdrag/par.UAV.M);
            
            %% Integration
            sig.xf=sig.xf+hc*dxf;
            
            %% Equivalent Input 
            d=dxf;
            sig.xDOFd=d(1);
            sig.yDOFd=d(2);
            sig.zDOFd=d(3);
            sig.yawDOFd=0;
        end
        %---------------------------------------------------
        
        function [sig]=DragEstimation(par,sig,sigxDOF,sigyDOF,h)
            % Equivalente External Disturbance Estimate dhat
            dxyhat=-[sigxDOF.theta(3);sigyDOF.theta(3)];
            sig.Fdraghat=par.UAV.M*(diag([par.gpx par.gpy])*dxyhat+diag([par.gix par.giy])*sig.intdhat);
            %% DRONE - Update Drag Estimator States
            sig.intdhat=sig.intdhat+h*dxyhat;            
        end
    end
end


