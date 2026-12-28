classdef lab_tools
% LAB_TOOLS Function library for the feedforward disturbance control project on a Peltier cell.
% Covers: identification/validation of G(s) and H(s), design of PI + static/dynamic FF,
% simulation of the 4 fan profiles, comparison with Arduino experimental data, and figure export.

    methods (Static)

        %% 1. Identification of G(s) and H(s) and comparison with the datasets
        function models = identify_models(dataDir, Ts)
            if nargin < 1 || isempty(dataDir), dataDir = 'data'; end
            if nargin < 2 || isempty(Ts), Ts = 0.2; end

            % G(s): Ve -> Vout (nofan_id / nofan_val)
            [dat_G_id,  t_G_id,  y_G_id]  = lab_tools.load_nofan(fullfile(dataDir, 'nofan_id.csv'),  Ts);
            [dat_G_val, t_G_val, y_G_val] = lab_tools.load_nofan(fullfile(dataDir, 'nofan_val.csv'), Ts);

            G21 = tfest(dat_G_id, 2, 1, 0);
            [yG_id,  fit_G_id]  = compare(dat_G_id,  G21);
            [yG_val, fit_G_val] = compare(dat_G_val, G21);

            % H(s): dVf -> Vout (fan_id / fan_val, fan step 6 -> 12 V)
            [dat_H_id,  t_H_id,  y_H_id,  y0H_id]  = lab_tools.load_fan(fullfile(dataDir, 'fan_id.csv'),  Ts);
            [dat_H_val, t_H_val, y_H_val, y0H_val] = lab_tools.load_fan(fullfile(dataDir, 'fan_val.csv'), Ts);

            H21     = tfest(dat_H_id, 2, 1, 0);
            optZero = compareOptions('InitialCondition', 'z');
            [yH_id,  fit_H_id]  = compare(dat_H_id,  H21, optZero);
            [yH_val, fit_H_val] = compare(dat_H_val, H21, optZero);

            models = struct( ...
                'Ts', Ts, 'G21', G21, 'H21', H21, ...
                'fit_G_id', fit_G_id, 'fit_G_val', fit_G_val, ...
                'fit_H_id', fit_H_id, 'fit_H_val', fit_H_val, ...
                't_G_id', t_G_id, 'y_G_id', y_G_id, 'yhat_G_id', yG_id.OutputData, ...
                't_G_val', t_G_val, 'y_G_val', y_G_val, 'yhat_G_val', yG_val.OutputData, ...
                't_H_id', t_H_id, 'y_H_id', y_H_id, 'yhat_H_id', yH_id.OutputData + y0H_id, ...
                't_H_val', t_H_val, 'y_H_val', y_H_val, 'yhat_H_val', yH_val.OutputData + y0H_val);

            fprintf('=== 1. Model identification and validation (2 poles, 1 zero, Ts = %.1f s) ===\n', Ts);
            fprintf('G(s) [nofan]: Fit ID = %5.2f%% | Fit VAL = %5.2f%% | dcgain = %.5f V/V\n', fit_G_id, fit_G_val, dcgain(G21));
            fprintf('H(s) [step] : Fit ID = %5.2f%% | Fit VAL = %5.2f%% | dcgain = %.6f V/V\n\n', fit_H_id, fit_H_val, dcgain(H21));
        end

        %% 2. Design of PI, static FF and dynamic FF + printed parameters (also for the Arduino)
        function ctrl = design_controllers(models, Kp_custom, Ki_custom)
            Ts = models.Ts;
            C  = pidtune(models.G21, 'PI');
            Kp = C.Kp;
            Ki = C.Ki;
            if nargin >= 2 && ~isempty(Kp_custom), Kp = Kp_custom; end
            if nargin >= 3 && ~isempty(Ki_custom), Ki = Ki_custom; end

            mu     = dcgain(-models.H21 / models.G21);
            M_stat = ss(mu);

            % Mirror any RHP zeros of G21 so that -H21/G21_mp is stable
            G21_mp = lab_tools.make_min_phase(models.G21);
            M_dyn  = minreal(-models.H21 / G21_mp);
            M_d    = c2d(M_dyn, Ts, 'tustin');

            ctrl = struct('Kp', Kp, 'Ki', Ki, 'mu', mu, ...
                'M_stat', M_stat, 'G21_mp', G21_mp, 'M_dyn', M_dyn, 'M_d', M_d);

            fprintf('=== 2. Controller design (Ts = %.1f s) ===\n', Ts);
            fprintf('PI           : Kp = %.4f, Ki = %.4f\n', Kp, Ki);
            fprintf('Static FF    : mu = %.6f V/V\n', mu);
            fprintf('--- M_dyn(s) continuous-time (-H21 / G21_mp) ---\n');
            zpk(M_dyn)
            fprintf('--- M_d(z) discrete-time (Tustin, Ts = %.1f s) ---\n', Ts);
            zpk(M_d)

            [num, den]  = tfdata(tf(M_d), 'v');
            [zd, pd, kd] = zpkdata(M_d, 'v');
            fprintf('--- Coefficients ready for the Arduino (float32) ---\n');
            fprintf('FF_M_B = { %.8ff, %.8ff, %.8ff, %.8ff };\n', num(1), num(2), num(3), num(4));
            fprintf('FF_M_A = { %.8ff, %.8ff, %.8ff, %.8ff };\n', den(1), den(2), den(3), den(4));
            if numel(zd) == 3 && numel(pd) == 3 && isreal(zd) && isreal(pd)
                zd = sort(zd, 'descend');
                pd = sort(pd, 'descend');
                B0 = [kd, 1.0, 1.0];
                B1 = [-kd * zd(1), -zd(2), -zd(3)];
                A1 = [-pd(1), -pd(2), -pd(3)];
                fprintf('FF_B0  = { %.8ff, %.8ff, %.8ff };\n', B0(1), B0(2), B0(3));
                fprintf('FF_B1  = { %.8ff, %.8ff, %.8ff };\n', B1(1), B1(2), B1(3));
                fprintf('FF_A1  = { %.8ff, %.8ff, %.8ff };\n', A1(1), A1(2), A1(3));
            end
            fprintf('\n');
        end

        %% 3. Generation and simulation of the 4 fan profiles
        function sim = simulate_profile(models, ctrl, profile_type, cfg)
            Ts = models.Ts;
            t  = (0:Ts:cfg.t_end)';

            switch profile_type
                case {'single_step', 0}
                    Vf     = cfg.Vf_init * ones(size(t));
                    Vf(t >= cfg.t_start) = cfg.Vf_step_post;
                    plot_title = sprintf('Single fan step (%.0f \\rightarrow %.0f V at t = %.0f s)', ...
                        cfg.Vf_init, cfg.Vf_step_post, cfg.t_start);

                case {'multistep_std', 1}
                    Vf = zeros(size(t));
                    for i = 1:numel(cfg.multi_times)
                        Vf(t >= cfg.multi_times(i)) = cfg.multi_levels(i);
                    end
                    seq_str = strjoin(arrayfun(@(v) sprintf('%.0f', v), cfg.multi_levels, 'UniformOutput', false), ' \\rightarrow ');
                    plot_title = sprintf('Standard multi-step (%s V)', seq_str);

                case {'multistep_rand', 2}
                    rng(cfg.seed);
                    Vf      = cfg.Vf_init * ones(size(t));
                    t_cur   = cfg.t_start;
                    n_steps = 0;
                    while t_cur < cfg.t_end
                        val = cfg.Vf_min + (cfg.Vf_max - cfg.Vf_min) * rand;
                        dt  = cfg.dt_min + (cfg.dt_max - cfg.dt_min) * rand;
                        Vf(t >= t_cur) = val;
                        t_cur   = t_cur + dt;
                        n_steps = n_steps + 1;
                    end
                    plot_title = sprintf('Random multi-step (%d steps, \\Deltat \\in [%.0f, %.0f] s, seed %d)', ...
                        n_steps, cfg.dt_min, cfg.dt_max, cfg.seed);

                case {'multiramp_rand', 3}
                    rng(cfg.seed);
                    t_nodes  = [0, cfg.t_start];
                    Vf_nodes = [cfg.Vf_init, cfg.Vf_init];
                    t_cur    = cfg.t_start;
                    while t_cur < cfg.t_end
                        t_cur           = min(cfg.t_end, t_cur + cfg.dt_min + (cfg.dt_max - cfg.dt_min) * rand);
                        t_nodes(end+1)  = t_cur; %#ok<AGROW>
                        Vf_nodes(end+1) = cfg.Vf_min + (cfg.Vf_max - cfg.Vf_min) * rand; %#ok<AGROW>
                    end
                    Vf     = interp1(t_nodes, Vf_nodes, t, 'linear');
                    plot_title = sprintf('Random multi-ramp (%d segments, \\Deltat \\in [%.0f, %.0f] s, seed %d)', ...
                        numel(t_nodes) - 2, cfg.dt_min, cfg.dt_max, cfg.seed);

                otherwise
                    error('Invalid profile type: use single_step, multistep_std, multistep_rand, multiramp_rand (or 0..3).');
            end

            t_zoom = max(0, cfg.t_start - 40);
            sim    = lab_tools.simulate_loop(models, ctrl, t, Vf, cfg.V_ref, cfg.Vf_ref, cfg.t_start, plot_title, t_zoom);
        end

        %% 4. Discrete-time closed-loop simulation engine (Ts = 0.2 s)
        function sim = simulate_loop(models, ctrl, t, Vf, V_ref, Vf_ref, t_eval, plot_title, t_zoom, indices, quiet)
            if nargin < 7  || isempty(t_eval),     t_eval     = 0; end
            if nargin < 8  || isempty(plot_title),     plot_title     = 'Control simulation'; end
            if nargin < 9  || isempty(t_zoom),     t_zoom     = max(0, t_eval - 40); end
            if nargin < 10 || isempty(indices),     indices     = 1:3; end
            if nargin < 11 || isempty(quiet), quiet = false; end

            Ts  = models.Ts;
            dVf = Vf - Vf_ref;
            Gd  = ss(c2d(models.G21, Ts, 'zoh'));
            Hd  = ss(c2d(models.H21, Ts, 'zoh'));

            ff_models = {ss(0), ctrl.M_stat, ss(ctrl.M_d)};
            names       = {'PI only', 'PI + static FF', 'PI + dynamic FF'};
            idx_eval   = (t >= t_eval);
            if ~any(idx_eval), idx_eval = true(size(t)); end

            if ~quiet
                fprintf('=== %s (V_ref=%.2f V, Vf_ref=%.1f V) ===\n', strrep(plot_title, '\rightarrow', '->'), V_ref, Vf_ref);
            end

            cases = repmat(struct('name', '', 'vp', [], 've', [], 'u_ff', [], ...
                                 'max_err_mV', [], 'iae', [], 've_min', [], 've_max', [], 'u_ff_max', []), 1, numel(indices));

            for idx_out = 1:numel(indices)
                i = indices(idx_out);
                [vp, ve, u_ff] = lab_tools.run_discrete_loop(Gd, Hd, ctrl.Kp, ctrl.Ki, ff_models{i}, Ts, V_ref, dVf);
                e = V_ref - vp(idx_eval);

                cases(idx_out).name       = names{i};
                cases(idx_out).vp         = vp;
                cases(idx_out).ve         = ve;
                cases(idx_out).u_ff       = u_ff;
                cases(idx_out).max_err_mV = max(abs(e)) * 1000;
                cases(idx_out).iae        = sum(abs(e)) * Ts;
                cases(idx_out).ve_min     = min(ve);
                cases(idx_out).ve_max     = max(ve);
                cases(idx_out).u_ff_max   = max(abs(u_ff));

                if ~quiet
                    fprintf('  %-17s -> max|e| = %5.2f mV | IAE = %6.4f V*s | max|u_ff| = %5.3f V | Ve in [%.2f, %.2f] V\n', ...
                        cases(idx_out).name, cases(idx_out).max_err_mV, cases(idx_out).iae, ...
                        cases(idx_out).u_ff_max, cases(idx_out).ve_min, cases(idx_out).ve_max);
                end
            end
            if ~quiet, fprintf('\n'); end

            sim = struct('t', t, 'Vf', Vf, 'dVf', dVf, 'V_ref', V_ref, 'Vf_ref', Vf_ref, ...
                         't_eval', t_eval, 't_zoom', t_zoom, 'plot_title', plot_title, 'cases', cases);
        end

        %% 5. Arduino experimental data vs simulation on the same Vf profile
        function exp_res = compare_experimental(models, ctrl, exp_cfg, cfg, dataDir, plot_title, base_name, exportDir, formats)
            field_keys     = {'pi', 'ff_stat', 'ff_din'};
            labels = {'PI only', 'PI + static FF', 'PI + dynamic FF'};
            idx_ctrl  = [1, 2, 3];
            colors    = {[0.08 0.42 0.40], [0.85 0.45 0.02], [0.15 0.32 0.76]};

            runs = struct('label', {}, 'idx_ctrl', {}, 'color', {}, ...
                              't', {}, 'vp', {}, 've', {}, 'vf', {}, 'uff', {}, ...
                              'sim_vp', {}, 'sim_ve', {}, 'sim_uff', {}, ...
                              'exp_max_mV', {}, 'exp_iae', {}, 'rmse_mV', {});

            for k = 1:3
                file_name = strtrim(exp_cfg.(field_keys{k}));
                if isempty(file_name), continue; end

                csvPath = file_name;
                if ~exist(csvPath, 'file')
                    csvPath = fullfile(dataDir, file_name);
                end
                if ~exist(csvPath, 'file')
                    fprintf('[WARNING] Experimental file not found (%s): skipped.\n', file_name);
                    continue;
                end

                tbl = readtable(csvPath);
                [t_raw, iu] = unique(tbl.t_s, 'stable');
                t_grid = (0:models.Ts:t_raw(end))';

                vp_exp = interp1(t_raw, tbl.Vpeltier(iu), t_grid, 'linear');
                ve_exp = interp1(t_raw, tbl.Ve(iu),       t_grid, 'linear');
                vf_exp = interp1(t_raw, tbl.Vf(iu),       t_grid, 'linear');
                if ismember('u_ff', tbl.Properties.VariableNames)
                    uff_exp = interp1(t_raw, tbl.u_ff(iu), t_grid, 'linear');
                else
                    uff_exp = zeros(size(t_grid));
                end

                % Re-simulate the model on the same Vf profile logged by the Arduino
                sim_i   = lab_tools.simulate_loop(models, ctrl, t_grid, vf_exp, cfg.V_ref, cfg.Vf_ref, ...
                    cfg.t_start, '', [], idx_ctrl(k), true);
                sim_case = sim_i.cases(1);

                idx_eval = (t_grid >= cfg.t_start);
                if ~any(idx_eval), idx_eval = true(size(t_grid)); end
                e_exp    = cfg.V_ref - vp_exp(idx_eval);
                rmse_mV  = sqrt(mean((vp_exp(idx_eval) - sim_case.vp(idx_eval)).^2)) * 1000;

                n = numel(runs) + 1;
                runs(n).label  = labels{k};
                runs(n).idx_ctrl   = idx_ctrl(k);
                runs(n).color     = colors{k};
                runs(n).t          = t_grid;
                runs(n).vp         = vp_exp;
                runs(n).ve         = ve_exp;
                runs(n).vf         = vf_exp;
                runs(n).uff        = uff_exp;
                runs(n).sim_vp     = sim_case.vp;
                runs(n).sim_ve     = sim_case.ve;
                runs(n).sim_uff    = sim_case.u_ff;
                runs(n).exp_max_mV = max(abs(e_exp)) * 1000;
                runs(n).exp_iae    = sum(abs(e_exp)) * models.Ts;
                runs(n).rmse_mV    = rmse_mV;
            end

            exp_res = runs;
            if isempty(runs)
                fprintf('[INFO] No experimental data set for "%s": comparison skipped.\n', strrep(plot_title, '\rightarrow', '->'));
                return;
            end

            fprintf('=== Experimental vs simulation (%s) ===\n', strrep(plot_title, '\rightarrow', '->'));
            for n = 1:numel(runs)
                fprintf('  %-17s -> Real max|e| = %5.2f mV | IAE = %6.4f V*s | RMSE(Real-Sim) = %5.2f mV\n', ...
                    runs(n).label, runs(n).exp_max_mV, runs(n).exp_iae, runs(n).rmse_mV);
            end
            fprintf('\n');

            % Figure A: real vs simulated for each loaded controller
            nP   = numel(runs);
            figA = figure('Color', 'w', 'Name', ['Real vs Sim - ' plot_title]);
            for n = 1:nP
                t = runs(n).t;
                subplot(nP, 2, 2*n - 1); hold on; grid on; box on;
                plot(t, runs(n).vp,     '-',  'Color', runs(n).color, 'LineWidth', 1.6, 'DisplayName', 'Real (Arduino)');
                plot(t, runs(n).sim_vp, '--', 'Color', [0.15 0.15 0.15],  'LineWidth', 1.5, 'DisplayName', 'Simulation');
                yline(cfg.V_ref, ':k', 'HandleVisibility', 'off');
                ylabel('V_{out} [V]');
                title(sprintf('%s - V_{out} (RMSE %.1f mV)', runs(n).label, runs(n).rmse_mV), 'FontSize', 10);
                if n == 1, legend('Location', 'southeast', 'FontSize', 8); end
                if n == nP, xlabel('Time [s]'); end

                subplot(nP, 2, 2*n); hold on; grid on; box on;
                plot(t, runs(n).ve,     '-',  'Color', runs(n).color, 'LineWidth', 1.4, 'DisplayName', 'V_e real');
                plot(t, runs(n).sim_ve, '--', 'Color', [0.15 0.15 0.15],  'LineWidth', 1.4, 'DisplayName', 'V_e sim');
                if any(runs(n).uff ~= 0)
                    plot(t, runs(n).uff, '-', 'Color', [0.48 0.18 0.37], 'LineWidth', 1.3, 'DisplayName', 'u_{ff} Arduino');
                end
                if any(runs(n).sim_uff ~= 0)
                    plot(t, runs(n).sim_uff, ':', 'Color', [0.48 0.18 0.37], 'LineWidth', 1.3, 'DisplayName', 'u_{ff} sim');
                end
                ylabel('V_e, u_{ff} [V]');
                title([runs(n).label ' - Actuator and FF'], 'FontSize', 10);
                if n == 1, legend('Location', 'northeast', 'FontSize', 8, 'NumColumns', 2); end
                if n == nP, xlabel('Time [s]'); end
            end
            sgtitle([plot_title ' : Real data vs Simulation'], 'FontSize', 11.5);
            lab_tools.export_figure(figA, [base_name '_real_vs_sim'], exportDir, formats, [22, 6.5*nP + 2]);

            % Figure B: direct overlay of the real data (if >= 2 runs are available)
            if nP >= 2
                t_max_all = max(arrayfun(@(p) max(p.t), runs));
                figB = figure('Color', 'w', 'Name', ['Real comparison - ' plot_title]);
                subplot(3,1,1); hold on; grid on; box on;
                for n = 1:nP
                    lbl = sprintf('%s (peak %.1f mV)', runs(n).label, runs(n).exp_max_mV);
                    plot(runs(n).t, (runs(n).vp - cfg.V_ref)*1000, '-', 'Color', runs(n).color, 'LineWidth', 1.6, 'DisplayName', lbl);
                end
                yline(0, ':k', 'HandleVisibility', 'off');
                xlim([max(0, cfg.t_start - 40), t_max_all]);
                ylabel('\DeltaV_{out} [mV]'); title([plot_title ' - Experimental comparison'], 'FontSize', 11);
                legend('Location', 'northeast', 'FontSize', 8.5);

                subplot(3,1,2); hold on; grid on; box on;
                for n = 1:nP
                    plot(runs(n).t, runs(n).ve, '-', 'Color', runs(n).color, 'LineWidth', 1.5);
                end
                xlim([0, t_max_all]); ylabel('V_e [V]');

                subplot(3,1,3); hold on; grid on; box on;
                plot(runs(1).t, runs(1).vf, '-', 'Color', [0.75 0.15 0.15], 'LineWidth', 1.6);
                xlim([0, t_max_all]); ylabel('V_f [V]'); xlabel('Time [s]');
                lab_tools.export_figure(figB, [base_name '_exp_comparison'], exportDir, formats, [19 15]);
            end
        end

        %% 6. Plot of the identified models + compare fit %
        function plot_models(models, base_name, exportDir, formats)
            if nargin < 3, exportDir = ''; end
            if nargin < 4 || isempty(formats), formats = {'png', 'pdf'}; end

            cData = [0.48 0.18 0.37];
            cMod  = [0.85 0.45 0.02];
            cFan  = [0.08 0.42 0.40];

            % G(s)
            figG = figure('Color', 'w', 'Name', 'G(s) validation');
            subplot(2,1,1); hold on; grid on; box on;
            plot(models.t_G_id, models.y_G_id,    '-',  'Color', cData, 'LineWidth', 1.8, 'DisplayName', 'Data nofan\_id');
            plot(models.t_G_id, models.yhat_G_id, '--', 'Color', cMod,  'LineWidth', 1.8, 'DisplayName', sprintf('G(s) 2p1z (Fit %.1f%%)', models.fit_G_id));
            ylabel('V_{out} [V]', 'FontSize', 10.5); xlim([0 max(models.t_G_id)]); ylim([0 0.66]);
            title('Identification and validation of G(s): V_e \rightarrow V_{out}', 'FontSize', 11.5);
            legend('Location', 'northeast', 'FontSize', 9);

            subplot(2,1,2); hold on; grid on; box on;
            plot(models.t_G_val, models.y_G_val,    '-',  'Color', cData, 'LineWidth', 1.8, 'DisplayName', 'Data nofan\_val');
            plot(models.t_G_val, models.yhat_G_val, '--', 'Color', cMod,  'LineWidth', 1.8, 'DisplayName', sprintf('G(s) 2p1z (VAL %.1f%%)', models.fit_G_val));
            xlabel('Time [s]', 'FontSize', 10.5); ylabel('V_{out} [V]', 'FontSize', 10.5);
            xlim([0 max(models.t_G_val)]); ylim([0 0.66]);
            legend('Location', 'northeast', 'FontSize', 9);
            lab_tools.export_figure(figG, [base_name '_G'], exportDir, formats, [18 13]);

            % H(s)
            figH = figure('Color', 'w', 'Name', 'H(s) validation');
            subplot(2,1,1); hold on; grid on; box on;
            plot(models.t_H_id, models.y_H_id,    '-',  'Color', cFan, 'LineWidth', 1.8, 'DisplayName', 'Data fan\_id');
            plot(models.t_H_id, models.yhat_H_id, '--', 'Color', cMod, 'LineWidth', 1.8, 'DisplayName', sprintf('H(s) 2p1z (Fit %.1f%%)', models.fit_H_id));
            ylabel('V_{out} [V]', 'FontSize', 10.5); xlim([min(models.t_H_id) max(models.t_H_id)]);
            title('Identification and validation of H(s): fan step 6 \rightarrow 12 V', 'FontSize', 11.5);
            legend('Location', 'northeast', 'FontSize', 9);

            subplot(2,1,2); hold on; grid on; box on;
            plot(models.t_H_val, models.y_H_val,    '-',  'Color', cFan, 'LineWidth', 1.8, 'DisplayName', 'Data fan\_val');
            plot(models.t_H_val, models.yhat_H_val, '--', 'Color', cMod, 'LineWidth', 1.8, 'DisplayName', sprintf('H(s) 2p1z (VAL %.1f%%)', models.fit_H_val));
            xlabel('Time [s]', 'FontSize', 10.5); ylabel('V_{out} [V]', 'FontSize', 10.5);
            xlim([min(models.t_H_val) max(models.t_H_val)]);
            legend('Location', 'northeast', 'FontSize', 9);
            lab_tools.export_figure(figH, [base_name '_H'], exportDir, formats, [18 13]);
        end

        %% 7. Simulation plots (PI only vs static FF vs dynamic FF)
        function plot_simulation(sim, base_name, exportDir, formats)
            if nargin < 3, exportDir = ''; end
            if nargin < 4 || isempty(formats), formats = {'png', 'pdf'}; end

            styles  = {'-', '--', '-'};
            colors = {[0.08 0.42 0.40], [0.85 0.45 0.02], [0.15 0.32 0.76]};
            t = sim.t;

            fig = figure('Color', 'w', 'Name', sim.plot_title);

            subplot(4,1,1); hold on; grid on; box on;
            for i = 1:3
                lbl = sprintf('%s (peak %.1f mV)', sim.cases(i).name, sim.cases(i).max_err_mV);
                plot(t, sim.cases(i).vp, styles{i}, 'Color', colors{i}, 'LineWidth', 1.7, 'DisplayName', lbl);
            end
            yline(sim.V_ref, ':k', 'LineWidth', 1.2, 'DisplayName', sprintf('V_{ref} = %.2f V', sim.V_ref));
            xlim([0 max(t)]); ylabel('V_{out} [V]', 'FontSize', 10);
            title(sim.plot_title, 'FontSize', 11.5);
            legend('Location', 'southeast', 'FontSize', 8.0, 'NumColumns', 2);

            subplot(4,1,2); hold on; grid on; box on;
            for i = 1:3
                plot(t, (sim.cases(i).vp - sim.V_ref)*1000, styles{i}, 'Color', colors{i}, 'LineWidth', 1.7);
            end
            yline(0, ':k', 'LineWidth', 1.0);
            xlim([sim.t_zoom max(t)]); ylabel('\DeltaV_{out} [mV]', 'FontSize', 10);
            title('Deviation from the set-point under disturbances', 'FontSize', 10.5);

            subplot(4,1,3); hold on; grid on; box on;
            for i = 1:3
                plot(t, sim.cases(i).ve, styles{i}, 'Color', colors{i}, 'LineWidth', 1.5);
            end
            h_uff = plot(t, sim.cases(3).u_ff, '-', 'Color', [0.48 0.18 0.37], 'LineWidth', 1.4);
            yMax = max([sim.cases.ve_max]) + 0.5;
            yMin = min([-0.2, min(sim.cases(3).u_ff) - 0.2]);
            xlim([0 max(t)]); ylim([yMin yMax]); ylabel('V_e, u_{ff} [V]', 'FontSize', 10);
            legend(h_uff, 'u_{ff} (dynamic)', 'Location', 'northeast', 'FontSize', 8.5);

            subplot(4,1,4); hold on; grid on; box on;
            plot(t, sim.Vf, '-', 'Color', [0.75 0.15 0.15], 'LineWidth', 1.7);
            xlim([0 max(t)]); ylim([min(sim.Vf)-2, max(sim.Vf)+2]);
            ylabel('V_f [V]', 'FontSize', 10); xlabel('Time [s]', 'FontSize', 10.5);
            title('Fan disturbance profile V_f', 'FontSize', 10.5);

            lab_tools.export_figure(fig, base_name, exportDir, formats, [19 17]);
        end

    end

    methods (Static, Access = private)

        function [dat, t, y_clean] = load_nofan(csvPath, Ts)
            tbl = readtable(csvPath);
            [~, i_off] = max(movmean(tbl.T0, 25));
            u = 6 * double((1:height(tbl))' <= i_off);
            dat = iddata(tbl.Vpeltier, u, Ts);
            t = tbl.t_s;
            y_clean = movmean(tbl.Vpeltier, 25);
        end

        function [dat_H, t_H, y_H_clean, y0H] = load_fan(csvPath, Ts)
            tbl = readtable(csvPath);
            i_sv = find(tbl.Vf ~= tbl.Vf(1), 1, 'first');
            nPre = round(50 / Ts);
            idx  = i_sv - nPre : height(tbl);
            y0H  = median(tbl.Vpeltier(i_sv - round(20/Ts) : i_sv - 1));

            dat_H     = iddata(tbl.Vpeltier(idx) - y0H, tbl.Vf(idx) - tbl.Vf(1), Ts);
            t_H       = tbl.t_s(idx);
            y_H_clean = movmean(tbl.Vpeltier(idx), 25);
        end

        function G_mp = make_min_phase(G)
            [z, p, k]  = zpkdata(G, 'v');
            idx_rhp    = real(z) > 0;
            z(idx_rhp) = -z(idx_rhp);
            k          = k * ((-1)^sum(idx_rhp));
            G_mp       = zpk(z, p, k);
        end

        function [vp, ve, u_ff] = run_discrete_loop(Gd, Hd, Kp, Ki, Md, Ts, V_ref, dVf)
            N         = length(dVf);
            vp        = zeros(N, 1);
            ve        = zeros(N, 1);
            u_ff      = zeros(N, 1);
            xg        = zeros(size(Gd.A, 1), 1);
            xh        = zeros(size(Hd.A, 1), 1);
            xm        = zeros(size(Md.A, 1), 1);
            integ_state = 0.0;

            for k = 1:N
                vp_k  = Gd.C * xg + Hd.C * xh;
                vp(k) = vp_k;

                uff_k   = Md.C * xm + Md.D * dVf(k);
                u_ff(k) = uff_k;
                xm      = Md.A * xm + Md.B * dVf(k);

                err      = V_ref - vp_k;
                I_cand   = integ_state + Ki * Ts * err;
                ve_unsat = Kp * err + I_cand + uff_k;
                ve_k     = min(max(ve_unsat, 0.0), 6.0);

                if (ve_unsat >= 0.0 && ve_unsat <= 6.0) || (ve_k >= 6.0 && err < 0.0) || (ve_k <= 0.0 && err > 0.0)
                    integ_state = I_cand;
                end
                ve(k) = ve_k;

                xg = Gd.A * xg + Gd.B * ve_k;
                xh = Hd.A * xh + Hd.B * dVf(k);
            end
        end

        function export_figure(fig, base_name, exportDir, formats, size_cm)
            % Force the light theme, so exported figures have a white background
            % even when MATLAB uses dark mode (theme() exists from R2025a)
            try
                theme(fig, 'light');
            catch
            end

            set(fig, 'Toolbar', 'none', 'Units', 'centimeters', 'Position', [2 2 size_cm(1) size_cm(2)], ...
                'PaperUnits', 'centimeters', 'PaperSize', size_cm, ...
                'PaperPositionMode', 'manual', 'PaperPosition', [0 0 size_cm(1) size_cm(2)]);

            if isempty(exportDir) || isempty(base_name), return; end
            if ~exist(exportDir, 'dir'), mkdir(exportDir); end

            for k = 1:numel(formats)
                ext = lower(formats{k});
                outPath = fullfile(exportDir, [base_name '.' ext]);
                if strcmp(ext, 'pdf')
                    print(fig, outPath, '-dpdf', '-vector');
                elseif strcmp(ext, 'png')
                    print(fig, outPath, '-dpng', '-r300');
                end
            end
        end

    end
end
