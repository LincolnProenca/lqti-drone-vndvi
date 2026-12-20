close all
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% x-DOF e y-DOF
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%sig.buff1=[sig.buff1;Td sig.y sig.yd sig.u sig.d];
    
vTd=sigxDOF.buff1(:,1);
vy=sigxDOF.buff1(:,2);
vyd=sigxDOF.buff1(:,3);
vu=sigxDOF.buff1(:,4);
vd=sigxDOF.buff1(:,5);
 
figure(1)
subplot(2,1,1)
plot(vTd,vyd,'r','LineWidth',2)
hold on
plot(vTd,vy,'b','LineWidth',2)
hold off
grid
subplot(2,1,2)
plot(vTd,vu,'b','LineWidth',2)
hold on
plot(vTd,vd,'r','LineWidth',2)
hold off
grid

vTd=sigyDOF.buff1(:,1);
vy=sigyDOF.buff1(:,2);
vyd=sigyDOF.buff1(:,3);
vu=sigyDOF.buff1(:,4);
vd=sigyDOF.buff1(:,5);

figure(2)
subplot(2,1,1)
plot(vTd,vyd,'r','LineWidth',2)
hold on
plot(vTd,vy,'b','LineWidth',2)
hold off
grid
subplot(2,1,2)
plot(vTd,vu,'b','LineWidth',2)
hold on
plot(vTd,vd,'r','LineWidth',2)
hold off
grid

vTd=sigzDOF.buff1(:,1);
vy=sigzDOF.buff1(:,2);
vyd=sigzDOF.buff1(:,3);
vu=sigzDOF.buff1(:,4);
vd=sigzDOF.buff1(:,5);

figure(3)
subplot(2,1,1)
plot(vTd,vyd,'r','LineWidth',2)
hold on
plot(vTd,vy,'b','LineWidth',2)
hold off
grid
subplot(2,1,2)
plot(vTd,vu,'b','LineWidth',2)
hold on
plot(vTd,vd,'r','LineWidth',2)
hold off
grid

vTd=sigyawDOF.buff1(:,1);
vy=sigyawDOF.buff1(:,2);
vyd=sigyawDOF.buff1(:,3);
vu=sigyawDOF.buff1(:,4);
vd=sigyawDOF.buff1(:,5);

figure(4)
subplot(2,1,1)
plot(vTd,vyd*180/pi,'r','LineWidth',2)
hold on
plot(vTd,vy*180/pi,'b','LineWidth',2)
hold off
grid
subplot(2,1,2)
plot(vTd,vu*180/pi,'b','LineWidth',2)
hold on
plot(vTd,vd*180/pi,'r','LineWidth',2)
hold off
grid


Xvy=sigxDOF.buff1(:,2);
Xvyd=sigxDOF.buff1(:,3);
Yvy=sigyDOF.buff1(:,2);
Yvyd=sigyDOF.buff1(:,3);

figure(5)
plot(Xvyd,Yvyd,'r','LineWidth',2)
hold on
plot(Xvy,Yvy,'b','LineWidth',2)
hold off