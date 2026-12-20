% Novos limites (12 parâmetros)
%lb = [1e-4*ones(1,4), 1e-4*ones(1,4), 0.01*ones(1,4)];
%ub = [10*ones(1,4), 10*ones(1,4), 0.99*ones(1,4)];
lb = [1e-6, 1e-6, 0.01];
ub = [10, 10, 0.99];

% Chute inicial
x0 = [1/10000, 1, 0.5^0.02];
%x0 = [5.695128304403054e-04, 0.743085006450438, 0.989999999860022];
%x0 = [0.345447192353424, 9.196686420270138, 0.989999703879813];
%x0 = [0.435737853623479, 6.53552624900050, 0.989999465891107];

% Otimização
options = optimoptions('fmincon','Display','iter','UseParallel',true);
[x_opt, fval] = fmincon(@costFunction, x0, [], [], [], [], lb, ub, [], options);

% ou com algoritmos genéticos (global)
%options = optimoptions('ga','Display','iter','UseParallel',true);
%[x_opt, fval] = ga(@costFunction, 12, [], [], [], [], lb, ub, [], options);

fprintf('\nResultados Otimizados:\n');
%fprintf('Qe:    [%.4f, %.4f, %.4f, %.4f]\n', x_opt(1:4));
%fprintf('R:     [%.4f, %.4f, %.4f, %.4f]\n', x_opt(5:8));
%fprintf('Gamma: [%.4f, %.4f, %.4f, %.4f]\n', x_opt(9:12));
%fprintf('Custo final: %.4f\n', fval);
fprintf('Melhor Qe: %.4f\n', x_opt(1));
fprintf('Melhor R: %.4f\n', x_opt(2));
fprintf('Melhor gamma: %.4f\n', x_opt(3));
fprintf('Custo final: %.4f\n', fval);