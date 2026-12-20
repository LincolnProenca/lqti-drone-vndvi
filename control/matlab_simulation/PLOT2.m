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
plot(vt,vx,'b','LineWidth',2)
title('{\bf Velocidade e Controle}','Interpreter','latex', 'FontSize', 12)
hold on
plot(vt,Cmdvx,'r','LineWidth',2)
ylabel('${\bf x}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,2)
plot(vt,vy,'b','LineWidth',2)
hold on
plot(vt,Cmdvy,'r','LineWidth',2)
ylabel('${\bf y}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,3)
plot(vt,vz,'b','LineWidth',2)
hold on
plot(vt,Cmdvz,'r','LineWidth',2)
ylabel('${\bf z}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,4)
plot(vt,vyaw,'b','LineWidth',2)
hold on
plot(vt,Cmdvyaw,'r','LineWidth',2)
ylabel('${\bf \psi}$', 'Interpreter', 'latex', 'FontSize', 14)
xlabel('${\bf t}$ (s)', 'Interpreter', 'latex', 'FontSize', 14)
grid

% === Figura 2: Posicao e Referencia ===
figure(2)
subplot(4,1,1)
plot(vt,px,'b','LineWidth',2)
title('{\bf Posicao e Referencia}','Interpreter','latex', 'FontSize', 12)
hold on
plot(vt,pxm,'r','LineWidth',2)
ylabel('${\bf x}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,2)
plot(vt,py,'b','LineWidth',2)
hold on
plot(vt,pym,'r','LineWidth',2)
ylabel('${\bf y}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,3)
plot(vt,pz,'b','LineWidth',2)
hold on
plot(vt,pzm,'r','LineWidth',2)
ylabel('${\bf z}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,4)
plot(vt,pyaw*180/pi,'b','LineWidth',2)
hold on
plot(vt,pyawm*180/pi,'r','LineWidth',2)
ylabel('${\bf \psi}$', 'Interpreter', 'latex', 'FontSize', 14)
xlabel('${\bf t}$ (s)', 'Interpreter', 'latex', 'FontSize', 14)
grid

% === Figura 3: Velocidade do Vento ===
figure(3)
subplot(3,1,1)
hold on
plot(timeWind,windX,'r','LineWidth',2)
title('{\bf Velocidade do vento}','Interpreter','latex', 'FontSize', 12)
ylabel('${\bf x}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(3,1,2)
hold on
plot(timeWind,windY,'r','LineWidth',2)
ylabel('${\bf y}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(3,1,3)
hold on
plot(timeWind,windZ,'r','LineWidth',2)
ylabel('${\bf z}$', 'Interpreter', 'latex', 'FontSize', 14)
xlabel('${\bf t}$ (s)', 'Interpreter', 'latex', 'FontSize', 14)
grid

% === Figura 4: Erros ===
% Cálculo dos erros
err_px = pxm - px;
err_py = pym - py;
err_pz = pzm - pz;
err_yaw = wrapToPi(pyawm - pyaw); % Corrige erro angular entre -pi e pi

figure(4)
subplot(4,1,1)
plot(vt, err_px, 'k', 'LineWidth', 2)
title('{\bf Erro de posicao}','Interpreter','latex', 'FontSize', 12)
ylabel('${\bf x}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,2)
plot(vt, err_py, 'k', 'LineWidth', 2)
ylabel('${\bf y}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,3)
plot(vt, err_pz, 'k', 'LineWidth', 2)
ylabel('${\bf z}$', 'Interpreter', 'latex', 'FontSize', 14)
grid

subplot(4,1,4)
plot(vt, err_yaw * 180/pi, 'k', 'LineWidth', 2)
ylabel('${\bf \psi}$', 'Interpreter', 'latex', 'FontSize', 14)
xlabel('${\bf t}$ (s)', 'Interpreter', 'latex', 'FontSize', 14)
grid

% === Figura 5: Trajetoria 3D ===
figure(5)
plot3(pxm, pym, pzm, 'k', 'LineWidth', 3)        % Trajetoria de referencia (preta)
hold on
plot3(px, py, pz, 'r', 'LineWidth', 2)           % Trajetoria real (vermelha)
plot3(px(1), py(1), pz(1), 'oc', 'LineWidth', 6) % Ponto inicial (círculo ciano)
plot3(pxm(end), pym(end), pzm(end), 'og', 'LineWidth', 6) % Ponto final (círculo verde)

xlabel('${\bf p_x}$ (m)', 'Interpreter', 'latex', 'FontSize', 14)
ylabel('${\bf p_y}$ (m)', 'Interpreter', 'latex', 'FontSize', 14)
zlabel('${\bf p_z}$ (m)', 'Interpreter', 'latex', 'FontSize', 14)
title('{\bf Trajetoria XYZ}', 'Interpreter', 'latex', 'FontSize', 12)
zlim([0 12])
grid on
axis equal
