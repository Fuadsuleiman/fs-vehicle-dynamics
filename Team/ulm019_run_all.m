%% ulm019_run_all.m
% Re-runs the whole ULM019 chain in order and stops at the first failure:
%   smoke test -> front K&C -> rear K&C -> roll baseline -> anti-roll bar decision
% Run after ANY change to the input sheet, tyre file or template code:
%   run(fullfile(currentProject().RootFolder,'Team','ulm019_run_all.m'))

runAllRoot  = currentProject().RootFolder;
addpath(fullfile(runAllRoot,'Team'));
runAllSteps = {'step0_smoke_test.m','ulm019_knc_front.m','ulm019_knc_rear.m', ...
               'ulm019_roll_baseline.m','ulm019_arb_decision.m'};
runAllT0 = tic;
for runAllK = 1:numel(runAllSteps)
    fprintf('\n################  %d/%d  %s  ################\n', runAllK, numel(runAllSteps), runAllSteps{runAllK});
    run(fullfile(runAllRoot,'Team',runAllSteps{runAllK}));
    switch runAllSteps{runAllK}
        case 'step0_smoke_test.m'
            if ~smokePass, error('run_all stopped: the smoke test failed (template code changed?).'); end
        case {'ulm019_knc_front.m','ulm019_knc_rear.m'}
            if ~all(ok), error('run_all stopped: %s has checks that do not agree.', runAllSteps{runAllK}); end
    end
end
fprintf('\nrun_all finished: all %d steps in %.0f s.\n\n', numel(runAllSteps), toc(runAllT0));
