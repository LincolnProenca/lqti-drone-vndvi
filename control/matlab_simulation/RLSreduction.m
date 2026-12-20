clear all

syms ts real

% Symb H
syms h11 h12 h13 h14 h15 h16 h17 h18 h22 h23 h24 h25 h26 h27 h28 h33 h34 h35 h36 h37 h38 h44 h45 h46 h47 h48 h55 h56 h57 h58 h66 h67 h68 h77 h78 h88 real

%syms T real
T=1/50;
syms kp s real;

%% Initial Param
gamma = 0.5;
gh = gamma^T;

%% Reference Model
c1=5;c2=3;c3=3*0.1571/3;c4=5;
yss=2;

%%%%%% x-DOF %%%%%%%%
ymtilde=((c1-c2)*cos(c3*ts)+c4*cos(((c1-c2)*c3/c2)*ts) + yss);

S=collect(laplace(ymtilde));
[nS,dS]=numden(S);
num=eval(coeffs(nS,'All'));
den=eval(coeffs(dS,'All'));
[Amc,Bmc,Cmc,Dmc]=tf2ss(num,den);

% [Vm,Em]=eig(Amc)
% invVm=inv(Vm);

Amx=expm(Amc*T);
Cmx=Cmc;
xm0x=Bmc;
%% 1DOF Linear Plant
% Continuos
Ac=[0 1;0 -kp];Bc=[0 kp]';Cc=[1 0];Dc=0;

% Discrete ZOH
Ad=expm(Ac*T);
Ads=expm(Ac*s);
Bd=int(Ads,0,T)*Bc;
Cd=[1 0];Dd=0;
%% Partial K*);

%% H-Matrix


% Construir matriz H simétrica
H = [h11 h12 h13 h14 h15 h16 h17 h18;
     h12 h22 h23 h24 h25 h26 h27 h28;
     h13 h23 h33 h34 h35 h36 h37 h38;
     h14 h24 h34 h44 h45 h46 h47 h48;
     h15 h25 h35 h45 h55 h56 h57 h58;
     h16 h26 h36 h46 h56 h66 h67 h68;
     h17 h27 h37 h47 h57 h67 h77 h78;
     h18 h28 h38 h48 h58 h68 h78 h88];
 
VH=[H(1,1:8) H(2,2:8) H(3,3:8) H(4,4:8) H(5,5:8) H(6,6:8) H(7,7:8) H(8,8:8)];


% H = [52.6334101099504,	20.6024519330030,	-469.319000517058,	4.97721748485912,	-11.3226277100745,	0.0906870518258517,	-0.0284979569785798,	0.530219715912279;
%  20.6024519330030,	10.2162277797894,	-182.594783493921,	2.79074753761095,	-4.41177716547765,	0.0508711785706812,	-0.0111550398808185,	0.264235786975587;
%  -469.319000517058,	-182.594783493921,	4188.82853290319,	-43.1367941100211,	101.035079891101,  -0.785613683152772,	0.254109180044117,	-4.69850502927987;
%  4.97721748485912,	2.79074753761095,	-43.1367941100211,	1.03540441873538,	-1.04796182410773,	0.0189372165527760,	-0.00269487630499801,	0.0723516786020272;
%  -11.3226277100745	-4.41177716547765	101.035079891101	-1.04796182410773	2.43711211624183	-0.0190877082447776	0.00613055009531251	-0.113527484683127;
%  0.0906870518258517,	0.0508711785706812,	-0.785613683152772,	0.0189372165527760,	-0.0190877082447776,	0.000346393806324802,	-4.91018099729528e-05,	0.00131887409816076;
%  -0.0284979569785798,	-0.0111550398808185,	0.254109180044117,	-0.00269487630499801,	0.00613055009531251,	-4.91018099729528e-05,	1.54300006451501e-05,	-0.000287083406180558;
%  0.530219715912279,	0.264235786975587,	-4.69850502927987,	0.0723516786020272,	-0.113527484683127,	0.00131887409816076,	-0.000287083406180558,	1.00683497461433];
%  
% % 
% % % Gain Star
Kx = [0.526620279669378,	0.262442002550444,	-4.66660887607784,	0.0718605138143464,	-0.112756794852737,	0.00130992082259127,	-0.000285134518981841];
% % 
% % % Setting up the A-dlyap Matrix
% % 
% Block A
A11 = Ad;   
A12 = zeros(2,5);  
A13 = Bd;           %%
A21 = zeros(5, 2);
A22 = Amx;    % Am (Complete knowledge)
A23 = zeros(5,1);    
A31 = -Kx(1:2)*A11;   %% Unkown
A32 = -Kx(3:7)*A22;
A33 = -Kx(1:2)*Bd;      %%

A = vpa(simplify([A11, A12, A13; A21, A22, A23; A31, A32, A33]),2);
% 
% % 
% % % Setting up Q_dlyap matriz
C = [Cd -Cmx];
Qe = 1;
R = 1;
Q_LQR = C'*Qe*C;
Q = [Q_LQR, zeros(7,1); zeros(1, 7), R];
% 
% 


% All the equations
JH=vpa(simplify(gh*A'*H*A - H),2);
%J=vpa(simplify(gh*A'*H*A - H+Q),2);

mask_a = arrayfun(@(x) ismember(sym('kp'), symvar(x)), JH);
[I,J]=find(mask_a==0);
Nij=length(I);

% inicializa vetor de coeficientes

%VH=[h18, h28, h38, h48, h58, h68, h78, h88];
% percorre cada variável e extrai seu coeficiente na expressão f
Cij=[];
for k=1:Nij
    c = sym(zeros(length(VH),1));
    for i = 1:length(VH)
        aux = coeffs(JH(I(k),J(k)), [VH(i)]);
        if (length(aux)==2)
            c(i)=aux(end);
        else
            c(i)=0;
        end
    end
    Cij=[Cij;c'];
end
Qij=[];
for k=1:Nij
    Qij(k)=Q(I(k),J(k));
end

%mask = arrayfun(@(x) isa(x, 'sym'), J(1,1))
% format short
%J_short = vpa(J, 2);
%J_short(:, 1)