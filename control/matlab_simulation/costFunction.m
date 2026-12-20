function J = costFunction(x)
    %Qe = x(1:4);     % Qe_x, Qe_y, Qe_z, Qe_yaw
    %R = x(5:8);      % R_x, R_y, R_z, R_yaw
    %gamma = x(9:12); % g_x, g_y, g_z, g_yaw
    Qe = x(1); 
    R = x(2); 
    gamma = x(3);

    % Verificação de limites
    if any(Qe <= 0) || any(R <= 0) || any(gamma <= 0) || any(gamma >= 1)
        J = 1e6;
        return;
    end

    try
        simOut = runDroneSim(Qe, R, gamma);
    catch
        J = 1e6;
        return;
    end

    % Dados da simulação
    buffX = simOut.sigxDOF;
    buffY = simOut.sigyDOF;
    buffZ = simOut.sigzDOF;
    buffYAW = simOut.sigyawDOF;
    px= buffX(:,2); py= buffY(:,2); pz= buffZ(:,2); pyaw= buffYAW(:,2);
    pxm= buffX(:,3); pym= buffY(:,3); pzm= buffZ(:,3); pyawm= buffYAW(:,3);
    Cmdvx= buffX(:,4); Cmdvy= buffY(:,4); Cmdvz= buffZ(:,4); Cmdvyaw= buffYAW(:,4);
    dx= buffX(:,5); dy= buffY(:,5); dz= buffZ(:,5); dyaw= buffYAW(:,5);
    

    % Erros
    err_px = pxm - px;
    err_py = pym - py;
    err_pz = pzm - pz;
    err_yaw = pyawm - pyaw;
    err_vx = dx - Cmdvx;
    err_vy = dy - Cmdvy;
    err_vz = dz - Cmdvz;
    err_vyaw = dyaw - Cmdvyaw;

    % Custo com pesos diferentes por DoF (opcional)
    cost_x = sum(err_px.^2);
    cost_y = sum(err_py.^2);
    cost_z = sum(err_pz.^2);
    cost_yaw = sum(err_yaw.^2);
    cost_vx = sum(err_vx.^2);
    cost_vy = sum(err_vy.^2);
    cost_vz = sum(err_vz.^2);
    cost_vyaw = sum(err_vyaw.^2);

    % Penalização para saturação
    umax = max([
        max(abs(Cmdvx)), ...
        max(abs(Cmdvy)), ...
        max(abs(Cmdvz)), ...
        max(abs(Cmdvyaw))
    ]);

    if umax > 3
        penalty = 1e3 * (umax - 3)^2;
    else
        penalty = 0;
    end

    % Custo total ponderado (você pode ajustar pesos, se quiser)
    J = cost_x + cost_y + cost_z + cost_yaw + cost_vx + cost_vy + cost_vz + cost_vyaw + penalty;
end

function simOut = runDroneSim(Qe, R, g)
    % Coloca os parâmetros no workspace base
    assignin('base', 'Qe', Qe);
    assignin('base', 'R', R);
    assignin('base', 'g', g);

    % Executa o script que usa essas variáveis
    evalin('base', 'Simula;');

    % Recupera os buffers do workspace base
    try
        simOut.sigxDOF = evalin('base', 'sigxDOF.buff1');
        simOut.sigyDOF = evalin('base', 'sigyDOF.buff1');
        simOut.sigzDOF = evalin('base', 'sigzDOF.buff1');
        simOut.sigyawDOF = evalin('base', 'sigyawDOF.buff1');
    catch
        warning('Falha ao recuperar buffer do workspace base.');
        simOut.buff = [];
    end
end


