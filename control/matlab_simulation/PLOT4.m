% Variáveis
vt = sigxDOF.buff1(:,1);
vx = sigxDOF.buff1(:,5);
vy = sigyDOF.buff1(:,5);
vz = sigzDOF.buff1(:,5);
vyaw = sigyawDOF.buff1(:,5);

Cmdvx = sigxDOF.buff1(:,4);
Cmdvy = sigyDOF.buff1(:,4);
Cmdvz = sigzDOF.buff1(:,4);
Cmdvyaw = sigyawDOF.buff1(:,4);

px = sigxDOF.buff1(:,2);
py = sigyDOF.buff1(:,2);
pz = sigzDOF.buff1(:,2);
pyaw = sigyawDOF.buff1(:,2);

pxm = sigxDOF.buff1(:,3);
pym = sigyDOF.buff1(:,3);
pzm = sigzDOF.buff1(:,3);
pyawm = sigyawDOF.buff1(:,3);

% === Figura 1: Velocidade e Controle ===
figure(1)
subplot(4,1,1)
hold on
plot(vt,Cmdvx,'r','LineWidth',2)
plot(vt,vx,'b--','LineWidth',2)
plot(vt_old,vx_old,'m','LineWidth',2)
title('{\bf Velocidade e Controle}','Interpreter','latex', 'FontSize', 12)

ylabel('${\bf x}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,2)
hold on
plot(vt,Cmdvy,'r','LineWidth',2)
plot(vt,vy,'b--','LineWidth',2)
plot(vt_old,vy_old,'m','LineWidth',2)

ylabel('${\bf y}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,3)
hold on
plot(vt,Cmdvz,'r','LineWidth',2)
plot(vt,vz,'b--','LineWidth',2)
plot(vt_old,vz_old,'m','LineWidth',2)

ylabel('${\bf z}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,4)
hold on
plot(vt,vyaw,'b--','LineWidth',2)
plot(vt_old,vyaw_old,'m','LineWidth',2)
plot(vt,Cmdvyaw,'r','LineWidth',2)
ylabel('${\bf \psi}$', 'Interpreter', 'latex', 'FontSize', 14)
xlabel('${\bf t}$ (s)', 'Interpreter', 'latex', 'FontSize', 14)
grid