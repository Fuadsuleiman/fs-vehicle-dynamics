%% ulm019_fullcar_steady_compare.m
% Full-car step 2c, part 2: the 3D steady-cornering results against both versions of the
% steady-state roll model. No new simulations - reads fullcar_steady_vs_model.csv written by
% ulm019_fullcar_steady.m.
%   v1  textbook simplification: only the elastic load transfer deflects the tyres
%   v2  rigid chassis: ALL load transfer (elastic + roll centres + unsprung) deflects the
%       tyres and the body rolls the same at both axles (now used by every ULM019 script)
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_fullcar_steady_compare.m'))

root   = currentProject().RootFolder;
addpath(fullfile(root,'Team'));
resDir = fullfile(root,'Team','Results','ULM019');
T  = readtable(fullfile(resDir,'fullcar_steady_vs_model.csv'),'TextType','string');
P  = ulm019_vehicle_params();
n  = height(T);
v1 = zeros(n,4);  v2 = v1;                    % [front LT %, roll deg/g, dWF, dWR]
for i = 1:n
    a = ulm019_roll_model_v1(P, T.BarF(i), T.BarR(i), T.LatAcc_g(i));
    b = ulm019_roll_model(P, T.BarF(i), T.BarR(i), T.LatAcc_g(i));
    v1(i,:) = [a.LLTDf a.rollGrad a.dWF a.dWR];
    v2(i,:) = [b.LLTDf b.rollGrad b.dWF b.dWR];
end
C = table(T.Setup, T.BarF, T.LatAcc_g, T.FrontLT3D_pct, round(v1(:,1),1), round(v2(:,1),1), ...
          T.Roll3D_degpg, round(v1(:,2),3), round(v2(:,2),3), ...
    'VariableNames', {'Setup','BarF','LatAcc_g','FrontLT_3D','FrontLT_v1','FrontLT_v2', ...
                      'Roll_3D','Roll_v1','Roll_v2'});
fprintf('\n=== 3D multibody car vs steady-state model, v1 (textbook) and v2 (rigid chassis) ===\n');
disp(C)
fprintf('Front load transfer, 3D minus model: v1 %+.1f to %+.1f points, v2 %+.1f to %+.1f points\n', ...
        min(T.FrontLT3D_pct - v1(:,1)), max(T.FrontLT3D_pct - v1(:,1)), ...
        min(T.FrontLT3D_pct - v2(:,1)), max(T.FrontLT3D_pct - v2(:,1)));
fprintf('Roll gradient, 3D / model: v1 x%.2f, v2 x%.2f\n\n', mean(T.Roll3D_degpg./v1(:,2)), mean(T.Roll3D_degpg./v2(:,2)));
writetable(C, fullfile(resDir,'fullcar_steady_vs_model_v1_v2.csv'));

barGrid = 0:50:2000;  ayP = mean(T.LatAcc_g);
G1 = ulm019_roll_model_v1(P, barGrid, 0*barGrid, ayP);
G2 = ulm019_roll_model(P, barGrid, 0*barGrid, ayP);
figure('Name','ULM019 - steady cornering: 3D car vs model v1 / v2');
subplot(1,2,1);
plot(barGrid, G1.LLTDf, '--', 'LineWidth', 1.2); hold on
plot(barGrid, G2.LLTDf, '-', 'LineWidth', 1.8);
plot(T.BarF, T.FrontLT3D_pct, 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.85 0.33 0.1]); grid on
xlabel('Front bar at the wheels (N*m/deg)'); ylabel('Front share of lateral load transfer (%)');
legend('Model v1 (textbook)','Model v2 (rigid chassis)','3D multibody car','Location','southeast');
title(sprintf('Balance at %.2f g', ayP));
subplot(1,2,2);
plot(barGrid, G1.rollGrad, '--', 'LineWidth', 1.2); hold on
plot(barGrid, G2.rollGrad, '-', 'LineWidth', 1.8);
plot(T.BarF, T.Roll3D_degpg, 'o', 'MarkerSize', 8, 'MarkerFaceColor', [0.85 0.33 0.1]); grid on
xlabel('Front bar at the wheels (N*m/deg)'); ylabel('Roll gradient (deg/g)');
legend('Model v1 (textbook)','Model v2 (rigid chassis)','3D multibody car','Location','northeast');
title('Body roll');
exportgraphics(gcf, fullfile(resDir,'fullcar_steady_vs_model_v1_v2.png'));
fprintf('Saved fullcar_steady_vs_model_v1_v2.csv and .png to %s\n\n', resDir);
