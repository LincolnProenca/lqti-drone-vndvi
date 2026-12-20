% Limpar workspace e fechar figuras
clear; clc; close all;

% Nome do arquivo
bagFileName = '2025-12-08-18-05-09.bag';
%bagFileName = '2025-12-08-18-19-27.bag'; % bag com referência completa e tempo correto

% Carregar a rosbag
try
    bag = rosbag(bagFileName);
catch
    error('Arquivo .bag não encontrado.');
end

% Definir tempo inicial global (para alinhar todos os gráficos em t=0)
t0 = bag.StartTime;

%% 1. Extração de Dados: Posição Real (x, y)
bSel_pos = select(bag, 'Topic', '/dji_sdk/local_position');
msgStructs_pos = readMessages(bSel_pos, 'DataFormat', 'struct');

time_pos = bSel_pos.MessageList.Time - t0; 
x_real = cellfun(@(m) m.Point.X, msgStructs_pos);
y_real = cellfun(@(m) m.Point.Y, msgStructs_pos);

%% 2. Extração de Dados: Referência (x_ref, y_ref)
bSel_ref = select(bag, 'Topic', '/rl_control/output_reference');
msgStructs_ref = readMessages(bSel_ref, 'DataFormat', 'struct');

if ~isempty(msgStructs_ref)
    % Referência real existe - usar diretamente
    time_ref = bSel_ref.MessageList.Time - t0;
    x_ref = cellfun(@(m) m.Vector.X, msgStructs_ref);
    y_ref = cellfun(@(m) m.Vector.Y, msgStructs_ref);
else
    % Não tem referência no bag: gerar artificialmente
    % Parâmetros para a referência artificial
    par.c1 = 5;
    par.c2 = 3;
    par.c3 = 3*0.1571/3;
    par.c4 = 5;

    % Busca última referência da outra bag (se desejar concatenar)
    % Aqui vamos assumir que a referência real não existe e
    % que queremos gerar para todo o vetor de tempo da posição.

    ts = time_pos;
    time_pos = time_pos - 2.8601;

    x_ref = (par.c1 - par.c2)*cos(par.c3*ts) + par.c4*cos(((par.c1 - par.c2)*par.c3/par.c2)*ts) +2;
    y_ref = (par.c1 - par.c2)*sin(par.c3*ts) - par.c4*sin(((par.c1 - par.c2)*par.c3/par.c2)*ts) +2;

    time_ref = ts;
end

%% 3. Extração de Dados: Sinal de Controle
bSel_ctrl = select(bag, 'Topic', '/dji_sdk/flight_control_setpoint_generic');
msgStructs_ctrl = readMessages(bSel_ctrl, 'DataFormat', 'struct');

if ~isempty(msgStructs_ctrl)
    time_ctrl = bSel_ctrl.MessageList.Time - t0;
    ctrl_signals = cell2mat(cellfun(@(m) m.Axes', msgStructs_ctrl, 'UniformOutput', false));
else
    time_ctrl = [];
    ctrl_signals = [];
end

%% Plotagem dos Gráficos

t_min = 0;
t_max = 180;

% Filtrar dados de posição real
idx_pos = time_pos >= t_min & time_pos <= t_max;
time_pos_f = time_pos(idx_pos);
x_real_f = x_real(idx_pos);
y_real_f = y_real(idx_pos);

% Filtrar dados de referência
idx_ref = time_ref >= t_min & time_ref <= t_max;
time_ref_f = time_ref(idx_ref);
x_ref_f = x_ref(idx_ref);
y_ref_f = y_ref(idx_ref);

% Filtrar dados de controle (se existirem)
if ~isempty(time_ctrl)
    idx_ctrl = time_ctrl >= t_min & time_ctrl <= t_max;
    time_ctrl_f = time_ctrl(idx_ctrl);
    ctrl_signals_f = ctrl_signals(idx_ctrl, :);
end

% Plano XY
figure('Name', 'Plano XY');
plot(x_real_f, y_real_f, 'b', 'LineWidth', 1.5, 'DisplayName', 'Real');
hold on;
plot(x_ref_f, y_ref_f, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Referência');
grid on; xlabel('X (m)'); ylabel('Y (m)'); title('Trajetória XY'); legend; axis equal;

% Figura com 2 subplots para posição X e Y
figure('Name', 'Posição X e Y no Tempo');

subplot(2,1,1);
plot(time_pos_f, x_real_f, 'b', 'LineWidth', 1.5, 'DisplayName', 'X Real');
hold on;
plot(time_ref_f, x_ref_f, 'r--', 'LineWidth', 1.5, 'DisplayName', 'X Ref');
xlim([t_min t_max]);
grid on; xlabel('Tempo (s)'); ylabel('X (m)');
title('Posição X vs Tempo'); legend;

subplot(2,1,2);
plot(time_pos_f, y_real_f, 'b', 'LineWidth', 1.5, 'DisplayName', 'Y Real');
hold on;
plot(time_ref_f, y_ref_f, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Y Ref');
xlim([t_min t_max]);
grid on; xlabel('Tempo (s)'); ylabel('Y (m)');
title('Posição Y vs Tempo'); legend;

% Figura com 2 subplots para erro de posição X e Y
x_ref_interp = interp1(time_ref_f, x_ref_f, time_pos_f, 'linear', 'extrap');
y_ref_interp = interp1(time_ref_f, y_ref_f, time_pos_f, 'linear', 'extrap');

erro_x = x_real_f - x_ref_interp;
erro_y = y_real_f - y_ref_interp;

rmse_x = sqrt(mean(erro_x.^2));
rmse_y = sqrt(mean(erro_y.^2));

fprintf('RMSE X: %.4f m\n', rmse_x);
fprintf('RMSE Y: %.4f m\n', rmse_y);

figure('Name', 'Erro de Posição X e Y no Tempo (Interpolado)');
subplot(2,1,1);
plot(time_pos_f, erro_x, 'k', 'LineWidth', 1.5);
xlim([t_min t_max]);
grid on; xlabel('Tempo (s)'); ylabel('Erro X (m)');
title('Erro de Posição X vs Tempo');

subplot(2,1,2);
plot(time_pos_f, erro_y, 'k', 'LineWidth', 1.5);
xlim([t_min t_max]);
grid on; xlabel('Tempo (s)'); ylabel('Erro Y (m)');
title('Erro de Posição Y vs Tempo');

if ~isempty(time_ctrl)
    figure('Name', 'Controle X e Y');

    subplot(2,1,1);
    plot(time_ctrl_f, ctrl_signals_f(:,1),'r', 'LineWidth', 1.5, 'DisplayName', 'X');
    xlim([t_min t_max]);
    grid on; xlabel('Tempo (s)'); ylabel('Comando');
    title('Sinal de Controle X'); legend;

    subplot(2,1,2);
    plot(time_ctrl_f, ctrl_signals_f(:,2),'b', 'LineWidth', 1.5, 'DisplayName', 'Y');
    xlim([t_min t_max]);
    grid on; xlabel('Tempo (s)'); ylabel('Comando');
    title('Sinal de Controle Y'); legend;
end
