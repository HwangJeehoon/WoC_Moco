classdef predsim_StopCallback < casadi.Callback
% IPOPT iteration callback that stops the solve once stopFile is deleted.
% Pass it as S.solver.nlpsol_options.iteration_callback: PredSim hands
% nlpsol_options to nlpsol, and IPOPT then ends with User_Requested_Stop
% at the next iteration, so PredSim saves and post-processes the current
% iterate as for any other exit.
% The inputs (the NLP solver outputs) are declared empty, which nlpsol
% accepts and which keeps the callback independent of the NLP size.
% PredSim saves S with the results; saveobj keeps only stopFile there, and
% loadobj makes a new callback from it.
    properties
        stopFile
    end

    methods
        function self = predsim_StopCallback(stopFile)
            self@casadi.Callback();
            self.stopFile = stopFile;
            construct(self, 'predsim_stop', struct());
        end

        function n = get_n_in(~)
            n = casadi.nlpsol_n_out();
        end

        function n = get_n_out(~)
            n = 1;
        end

        function name = get_name_in(~, i)
            name = casadi.nlpsol_out(i);
        end

        function name = get_name_out(~, ~)
            name = 'stop';
        end

        function sp = get_sparsity_in(~, ~)
            sp = casadi.Sparsity(0, 0);
        end

        function sp = get_sparsity_out(~, ~)
            sp = casadi.Sparsity.scalar();
        end

        function out = eval(self, ~)
            out = {double(~isfile(self.stopFile))};
        end

        function s = saveobj(self)
            s = struct('stopFile', self.stopFile);
        end
    end

    methods (Static)
        function self = loadobj(s)
            self = predsim_StopCallback(s.stopFile);
        end
    end
end
