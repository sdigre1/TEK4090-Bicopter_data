%% Compare_ARX_Models: how ARX1, ARX2 and ARX3 differ
% Paper figures that show the three identified models side by side:
%   Fig. 1  Step responses to a +15 PWM step (the RBS level of the runs)
%   Fig. 2  Bode diagram, input u -> logged angle theta
%   Fig. 3  Pole-zero maps: one panel per model and a zoom near z = 1
%   Fig. 4  Simulation on the validation run:
%           (a) against the measured angle, as compare(z_val,G1,G2,G3,Inf)
%           (b) ARX2 and ARX3 against the ARX1 output (ARX1 = truth plant
%               in the closed-loop simulations)
%   Fig. 6  The quality ladder from ARX_ladder.mat: fit vs ARX1 and DC gain
%           against the added noise (every level x seed), and step
%           responses of the representative models of several levels
%   Fig. 7  The same models in the s-plane (s = ln(z)/Ts): poles and zeros
%           near the origin, and each step response with its best
%           second-order-plus-dead-time fit (wn, zeta, Td)
% ARX2 and ARX3 were identified for 10 noise seeds each (ARX2_ensemble.mat,
% ARX3_ensemble.mat). The saved model is drawn as a line and the spread over
% the seeds as a shaded band (min-max by default, see "band" below).
%
% Reads only:  ARX1.mat, ARX2.mat, ARX3.mat, ARX2_ensemble.mat,
%              ARX3_ensemble.mat, ARX_ladder.mat (../1_ARX_identification/, written by step 1)
%              and the validation run openloop_VAL_*.mat (../0_Collect_IO_data/).
% Writes only: figures/ in this folder (PDF + PNG of every figure,
%              ARX_comparison_metrics.csv, ARX_ladder_levels.csv,
%              ARX_splane.csv and ARX_splane_roots.csv).
%              No other file is changed.
%
% The validation run is lined up exactly as in Run_Bicopter_ARX_Models
% (input rebuilt from en, motors-off tail dropped, mean removed), so the
% fits match ARX_quality_summary.csv.
%
% Written without MATLAB access: untested. Needs the System Identification
% Toolbox (iddata, idpoly, compare, idinput) and R2020b or newer
% (tiledlayout legends, exportgraphics).

%% Settings
repo = repo_root();                       % any current folder works (see repo_root at the end)
here = fullfile(repo, '2_ARX_quality_models');

% Where to look (first folder that has the file wins)
model_dirs = {fullfile(repo,'1_ARX_identification'), here};
data_dirs  = {fullfile(repo,'0_Collect_IO_data'), here};
val_file   = "";      % "" = the run the models were scored on (ARX1.info.file_val), else give a path
out_dir    = fullfile(here, 'figures');
save_figs  = true;
show_native_compare = true;   % also draw MATLAB's own compare() plot (saved as PNG only)

% What to plot
u_step  = 15;           % step size [PWM counts], same as the RBS level +-15 of the 19 Dec runs
t_step  = 3;            % step response length [s]
f_range = [0.01 50];    % Bode frequency range [Hz], 50 Hz = Nyquist
f_band  = 50/30;        % RBS band edge [Hz] (band [0 1/30] of Nyquist = 0 to 1.67 Hz)
t_show  = [10 20];      % time window shown in Fig. 4 [s]; the fits use the whole run
band    = 'minmax';     % ensemble band: 'minmax' over the seeds, or 'std' (saved model +- n_std*std)
n_std   = 2;
pz_lim  = 1.5;          % half-width of the pole-zero panels
pz_zoom = [0.93 1.25 -0.06 0.06];   % zoom near z = 1: [Re_min Re_max Im_min Im_max], holds the slowest
                        % pole and the non-minimum-phase zero of every model (all on the real axis)
to_deg  = 180/pi;       % angles are plotted in degrees

% Fresh input used for the ladder score fit_ref_sim (same as Run_Bicopter_ARX_Models)
seed_ref = 3;  u_band = [0 1/30];  u_amp = 7;

% Paper style (IEEE: one column 3.5 in, two columns 7.16 in)
col1 = 3.5;  col2 = 7.16;
font = 'Times New Roman';  fs = 8;  png_dpi = 300;
lw = 1.1;                              % model lines
band_alpha = 0.22;
C = struct('ARX1', [0.098 0.098 0.098], ...   % #191919, reference
           'ARX2', [0.145 0.490 0.878], ...   % #257de0
           'ARX3', [0.957 0.447 0.188], ...   % #f47230
           'meas', [0.612 0.612 0.612], ...   % measured angle
           'ref',  [0.700 0.700 0.700], ...   % ARX1 drawn for reference
           'exc',  [0.935 0.935 0.935]);      % excited frequency band
LS = struct('ARX1', '-', 'ARX2', '--', 'ARX3', '-.');
if strcmp(band, 'std')
    band_txt = sprintf('\\pm%g\\sigma', n_std);
else
    band_txt = 'range';
end

%% Load the models and the noise-seed ensembles
names = {'ARX1','ARX2','ARX3'};
mdir = first_dir_with(model_dirs, 'ARX1.mat');
fprintf('Models from %s\n', mdir);
M = struct();  Ens = struct();  has_ens = struct();
for i = 1:3
    nm = names{i};
    M.(nm) = load(fullfile(mdir, [nm '.mat']));
    fe = fullfile(mdir, [nm '_ensemble.mat']);
    has_ens.(nm) = isfile(fe);
    if has_ens.(nm)
        E = load(fe);
        n_mem  = size(E.a, 1);
        stable = false(n_mem, 1);
        for r = 1:n_mem, stable(r) = max(abs(roots(E.a(r,:)))) < 1; end
        if ~all(stable)
            warning('%s ensemble: %d unstable member(s) left out of the bands.', nm, nnz(~stable));
        end
        rep = find(E.seeds(:) == M.(nm).noise_seed, 1);
        if isempty(rep) || max(abs(E.a(rep,:) - M.(nm).a(:).')) > 1e-10
            warning('%s.mat is not one of the rows of %s_ensemble.mat.', nm, nm);
        end
        Ens.(nm) = struct('a', E.a(stable,:), 'b', E.b(stable,:), 'seeds', E.seeds(stable));
        fprintf('%s: noise %.2f x std(y), %d seeds in the band, saved model = seed %d\n', ...
            nm, E.noise_factor, nnz(stable), M.(nm).noise_seed);
    end
end
Ts = M.ARX1.Ts;

%% Load the validation run and line it up as in Run_Bicopter_ARX_Models
f_val = pick_val_file(val_file, M.ARX1, data_dirs);
fprintf('Validation run: %s\n', f_val);
R = load(f_val);
assert(abs(R.Ts - Ts) < 1e-12, 'Validation run has another Ts than the models.');
[u_app, AL] = applied_input(double(R.u(:)), R.en(:));
n_skip = 0;
if isfield(M.ARX1, 'info') && isfield(M.ARX1.info, 'n_skip'), n_skip = double(M.ARX1.info.n_skip); end
k = (n_skip+1 : AL.last).';
z_val = detrend(iddata(double(R.y(k)), u_app(k), Ts, ...
    'Name','Validation run', 'InputName','u', 'OutputName','theta'), 0);
y_val = z_val.OutputData;
N = numel(y_val);
t = (0:N-1).' * Ts;

% Fresh RBS input (never sent to the rig), only to reproduce fit_ref_sim
rng_old = rng;
rng(seed_ref);
u_ref = idinput(numel(R.u), 'rbs', u_band, [-u_amp u_amp]);
rng(rng_old);

%% Responses of every model and every ensemble member
n_st = round(t_step/Ts) + 1;
t_st = (0:n_st-1).' * Ts;
f = logspace(log10(f_range(1)), log10(f_range(2)), 600).';
w = 2*pi*f*Ts;                          % [rad/sample]

y1_val = filter(M.ARX1.b, M.ARX1.a, z_val.InputData);   % ARX1 output, noise free
y1_ref = filter(M.ARX1.b, M.ARX1.a, u_ref);
ph_ref = angle(arx_freq(M.ARX1.a, M.ARX1.b, w(1))) * 180/pi;   % all phases start on ARX1's branch
arg = {Ts, z_val, u_ref, y1_val, y1_ref, n_st, u_step, w, ph_ref};

Rep = struct();  Mem = struct();
for i = 1:3
    nm = names{i};
    Rep.(nm) = model_responses(M.(nm).a, M.(nm).b, arg{:});
    if has_ens.(nm)
        for r = 1:size(Ens.(nm).a, 1)
            Mem.(nm)(r) = model_responses(Ens.(nm).a(r,:), Ens.(nm).b(r,:), arg{:});
        end
    end
end
n_seeds = 0;
for i = 1:3
    if has_ens.(names{i}), n_seeds = max(n_seeds, numel(Mem.(names{i}))); end
end
band_lbl = sprintf('%s, %d seeds', band_txt, n_seeds);
ens_names = names(cellfun(@(n) has_ens.(n), names));    % models with a band
ens_back  = fliplr(ens_names);                         % draw ARX3 band first, ARX2 on top

%% Fig. 1: step responses
fig1 = new_fig('ARX step responses', col1, 2.8);
ax = axes(fig1);  hold(ax, 'on');
h = gobjects(0);  lbl = {};
for i = 1:numel(ens_back)
    nm = ens_back{i};
    h(end+1) = draw_band(ax, t_st, [Mem.(nm).step]*to_deg, Rep.(nm).step*to_deg, ...
        C.(nm), band, n_std, band_alpha); %#ok<SAGROW>
    lbl{end+1} = sprintf('%s %s', nm, band_lbl); %#ok<SAGROW>
end
yline(ax, 0, '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 0.5, 'HandleVisibility', 'off');
hl = gobjects(1, 3);
for i = 1:3
    nm = names{i};
    hl(i) = plot(ax, t_st, Rep.(nm).step*to_deg, LS.(nm), 'Color', C.(nm), 'LineWidth', lw);
end
lbl_l = cellfun(@(n) sprintf('%s (DC ratio %.2f)', n, Rep.(n).dc/Rep.ARX1.dc), names, 'UniformOutput', false);
legend(ax, [hl fliplr(h)], [lbl_l fliplr(lbl)], 'Location', 'northoutside', ...
    'NumColumns', 2, 'Box', 'off');
xlabel(ax, 'Time [s]');
ylabel(ax, sprintf('\\theta [deg], step u = +%g PWM', u_step));
xlim(ax, [0 t_step]);
style_fig(fig1, font, fs);
save_fig(fig1, out_dir, 'ARX_step', save_figs, png_dpi);

%% Fig. 2: Bode diagram
fig2 = new_fig('ARX Bode diagram', col1, 3.6);
tl = tiledlayout(fig2, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
bode_q = {'mag', 'ph'};
ylabs  = {'Magnitude [dB]', 'Phase [deg]'};
steps  = [10 90];                       % y-limits rounded to multiples of these
ax2 = gobjects(1, 2);
for p = 1:2
    ax = nexttile(tl);  hold(ax, 'on');  set(ax, 'XScale', 'log');
    ax2(p) = ax;
    allv = Rep.ARX1.(bode_q{p});
    for i = 1:3
        nm = names{i};
        allv = [allv; Rep.(nm).(bode_q{p})]; %#ok<AGROW>
        if has_ens.(nm), allv = [allv; reshape([Mem.(nm).(bode_q{p})], [], 1)]; end %#ok<AGROW>
    end
    yl = [floor(min(allv)/steps(p)) ceil(max(allv)/steps(p))] * steps(p);
    hx = patch(ax, [f_range(1) f_band f_band f_range(1)], yl([1 1 2 2]), C.exc, 'EdgeColor', 'none');
    h = gobjects(0);  lbl = {};
    for i = 1:numel(ens_back)
        nm = ens_back{i};
        h(end+1) = draw_band(ax, f, [Mem.(nm).(bode_q{p})], Rep.(nm).(bode_q{p}), ...
            C.(nm), band, n_std, band_alpha); %#ok<SAGROW>
        lbl{end+1} = sprintf('%s %s', nm, band_lbl); %#ok<SAGROW>
    end
    hl = gobjects(1, 3);
    for i = 1:3
        nm = names{i};
        hl(i) = plot(ax, f, Rep.(nm).(bode_q{p}), LS.(nm), 'Color', C.(nm), 'LineWidth', lw);
    end
    ylim(ax, yl);  xlim(ax, f_range);
    ylabel(ax, ylabs{p});
    set(ax, 'XMinorGrid', 'on');
    if p == 2                           % phase ticks: multiples of 90 deg, at most ~6 ticks
        cand = [90 180 360 720 1440];
        dt = cand(find(diff(yl) ./ cand <= 6, 1));
        if isempty(dt), dt = cand(end); end
        set(ax, 'YTick', ceil(yl(1)/dt)*dt : dt : yl(2));
    end
end
xlabel(ax2(2), 'Frequency [Hz]');
set(ax2(1), 'XTickLabel', []);
linkaxes(ax2, 'x');
lg = legend(ax2(2), [hl fliplr(h) hx], [names fliplr(lbl) {sprintf('Excited band (0-%.2f Hz)', f_band)}], ...
    'NumColumns', 2, 'Box', 'off');
lg.Layout.Tile = 'north';
style_fig(fig2, font, fs);
save_fig(fig2, out_dir, 'ARX_bode', save_figs, png_dpi);

%% Fig. 3: pole-zero maps
fig3 = new_fig('ARX pole-zero maps', col2, 2.55);
tl = tiledlayout(fig3, 1, 4, 'TileSpacing', 'compact', 'Padding', 'compact');
th = linspace(0, 2*pi, 721);
h_rep = gobjects(1, 3);  h_ens = struct();  h_ref = gobjects(0);
for i = 1:4
    ax = nexttile(tl);  hold(ax, 'on');
    plot(ax, cos(th), sin(th), '-', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.5);
    xline(ax, 0, ':', 'Color', [0.7 0.7 0.7]);  yline(ax, 0, ':', 'Color', [0.7 0.7 0.7]);
    if i <= 3
        show = names(i);  lim = [-pz_lim pz_lim -pz_lim pz_lim];
        title(ax, sprintf('(%c) %s', 'a'+i-1, names{i}), 'FontWeight', 'normal');
        if i > 1                      % ARX1 behind the other models, for reference
            h_ref = plot(ax, real(Rep.ARX1.poles), imag(Rep.ARX1.poles), 'x', 'Color', C.ref, 'MarkerSize', 5);
            plot(ax, real(Rep.ARX1.zeros), imag(Rep.ARX1.zeros), 'o', 'Color', C.ref, 'MarkerSize', 4);
        end
    else
        show = names;  lim = pz_zoom;
        title(ax, '(d) Zoom near z = 1', 'FontWeight', 'normal');
    end
    for j = 1:numel(show)             % ensemble clouds first, saved models on top
        nm = show{j};
        if has_ens.(nm)
            P = vertcat(Mem.(nm).poles);  Z = vertcat(Mem.(nm).zeros);
            h_ens.(nm) = plot(ax, real(P), imag(P), '.', 'Color', tint(C.(nm)), 'MarkerSize', 5);
            plot(ax, real(Z), imag(Z), 'o', 'Color', tint(C.(nm)), 'MarkerSize', 2.5);
        end
    end
    for j = 1:numel(show)
        nm = show{j};  q = find(strcmp(names, nm));
        h_rep(q) = plot(ax, real(Rep.(nm).poles), imag(Rep.(nm).poles), 'x', ...
            'Color', C.(nm), 'MarkerSize', 6, 'LineWidth', 1);
        plot(ax, real(Rep.(nm).zeros), imag(Rep.(nm).zeros), 'o', ...
            'Color', C.(nm), 'MarkerSize', 4.5, 'LineWidth', 0.8);
        if i <= 3                     % zeros of the saved model outside the panel
            zz = Rep.(nm).zeros;
            n_out = nnz(real(zz) < lim(1) | real(zz) > lim(2) | imag(zz) < lim(3) | imag(zz) > lim(4));
            if n_out > 0
                text(ax, 0.97, 0.05, sprintf('%d zero(s) off the plot', n_out), ...
                    'Units', 'normalized', 'HorizontalAlignment', 'right');
            end
        end
    end
    if i <= 3
        set(ax, 'DataAspectRatio', [1 1 1]);
    else                                % zoom: square box like the others, data stretched vertically
        set(ax, 'PlotBoxAspectRatio', [1 1 1]);
    end
    axis(ax, lim);
    xlabel(ax, 'Re z');
    if i == 1
        ylabel(ax, 'Im z');
        text(ax, 0.03, 0.95, '\times pole   \circ zero', 'Units', 'normalized', 'VerticalAlignment', 'top');
    end
end
h_lg = h_rep;
lbl  = cellfun(@(n) sprintf('%s (\\tau_{dom} = %.2f s)', n, Rep.(n).tau), names, 'UniformOutput', false);
for i = 1:numel(ens_names)
    h_lg(end+1) = h_ens.(ens_names{i}); %#ok<SAGROW>
    lbl{end+1}  = sprintf('%s, %d seeds', ens_names{i}, numel(Mem.(ens_names{i}))); %#ok<SAGROW>
end
if ~isempty(h_ref)                    % legend handles must live in the axes the legend is on
    h_lg(end+1) = plot(ax, NaN, NaN, 'x', 'Color', C.ref, 'MarkerSize', 5);
    lbl{end+1} = 'ARX1 (reference, panels b-c)';
end
lg = legend(ax, h_lg, lbl, 'NumColumns', 3, 'Box', 'off');
lg.Layout.Tile = 'south';
style_fig(fig3, font, fs);
save_fig(fig3, out_dir, 'ARX_pzmap', save_figs, png_dpi);

%% Fig. 4: simulation on the validation run
% (a) compare(z_val, G, Inf) for each model: pure simulation from the
%     validation input, initial state estimated (compare's default), the
%     same score as fit_val_sim in ARX_quality_summary.csv.
% (b) zero-initial-state simulation of each model on the same input,
%     scored against the ARX1 output (the truth plant of the simulations).
fig4 = new_fig('ARX simulation on the validation run', col2, 4.2);
tl = tiledlayout(fig4, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
iw = t >= t_show(1) & t <= t_show(2);        % only the shown window is drawn
tw = t(iw);
panels = {'ycmp', 'ysim'};
ax4 = gobjects(1, 2);
hb_all = struct();
for p = 1:2
    ax = nexttile(tl);  hold(ax, 'on');
    ax4(p) = ax;
    h = gobjects(0);  lbl = {};
    if p == 1
        h(end+1) = plot(ax, tw, y_val(iw)*to_deg, '-', 'Color', C.meas, 'LineWidth', 0.6); %#ok<SAGROW>
        lbl{end+1} = 'Measured (validation run)'; %#ok<SAGROW>
    end
    for i = 1:numel(ens_back)
        nm = ens_back{i};
        Y = [Mem.(nm).(panels{p})];
        hb = draw_band(ax, tw, Y(iw,:)*to_deg, Rep.(nm).(panels{p})(iw)*to_deg, ...
            C.(nm), band, n_std, band_alpha);
        hb_all.(nm) = hb;
    end
    for i = 1:3
        nm = names{i};
        h(end+1) = plot(ax, tw, Rep.(nm).(panels{p})(iw)*to_deg, LS.(nm), 'Color', C.(nm), 'LineWidth', lw); %#ok<SAGROW>
        if p == 1
            lbl{end+1} = sprintf('%s (fit %.1f %%)', nm, Rep.(nm).fit_val); %#ok<SAGROW>
        elseif i == 1
            lbl{end+1} = 'ARX1 (reference)'; %#ok<SAGROW>
        else
            lbl{end+1} = sprintf('%s (fit vs ARX1 %.1f %%)', nm, Rep.(nm).fit_ARX1_val); %#ok<SAGROW>
        end
    end
    for i = 1:numel(ens_names)
        h(end+1) = hb_all.(ens_names{i}); %#ok<SAGROW>
        lbl{end+1} = sprintf('%s %s', ens_names{i}, band_lbl); %#ok<SAGROW>
    end
    legend(ax, h, lbl, 'Location', 'northoutside', 'Orientation', 'horizontal', ...
        'NumColumns', 3, 'Box', 'off');
    ylabel(ax, '\theta [deg]');
    text(ax, 0.005, 0.94, sprintf('(%c)', 'a'+p-1), 'Units', 'normalized', ...
        'BackgroundColor', 'w', 'Margin', 1, 'VerticalAlignment', 'top');
end
xlabel(ax4(2), 'Time [s]');
linkaxes(ax4, 'x');
xlim(ax4(1), [max(t_show(1), t(1)) min(t_show(2), t(end))]);
style_fig(fig4, font, fs);
save_fig(fig4, out_dir, 'ARX_validation_sim', save_figs, png_dpi);

if show_native_compare
    G = struct();
    for i = 1:3, G.(names{i}) = make_idpoly(M.(names{i}).a, M.(names{i}).b, Ts); end
    fig5 = figure('Name', 'compare(z_val, G1, G2, G3, Inf)', 'Color', 'w');
    light_theme(fig5);
    compare(z_val, G.ARX1, G.ARX2, G.ARX3, Inf);
    if save_figs && isgraphics(fig5, 'figure')
        try
            exportgraphics(fig5, fullfile(out_dir, 'ARX_compare_native.png'), 'Resolution', png_dpi);
        catch err
            warning('ARX_compare_native.png not saved: %s', err.message);
        end
    end
end

%% Numbers behind the figures
% fit_val_sim       : compare(z_val, G, Inf) on the validation run [%]
% fit_vs_ARX1_val   : simulation fit against ARX1 on the validation input [%]
% fit_vs_ARX1_fresh : same on the fresh RBS input (seed_ref), = fit_ref_sim of the summary
% *_saved           : the value stored in ARXn.mat, to check that this script agrees
% dc_ratio          : DC gain relative to ARX1;  dc_deg_per_pwm : DC gain [deg per PWM count]
% p_dom, tau_dom_s  : slowest pole and its time constant -Ts/ln|p| [s]
% n_zeros_outside_uc: non-minimum-phase zeros;  gain_nyquist_dB : |G| at 50 Hz
% *_ens_min/max     : range over the noise seeds (NaN for ARX1)
col  = @(fun) cellfun(fun, names).';
erng = @(nm, fld, fun) ens_stat(Mem, has_ens, nm, fld, fun);
model              = string(names).';
noise_factor       = col(@(n) get_or(M.(n), 'noise_factor', 0));
fit_val_sim        = col(@(n) Rep.(n).fit_val);
fit_val_sim_saved  = col(@(n) get_or(M.(n), 'fit_val_sim', NaN));
fit_vs_ARX1_val    = col(@(n) Rep.(n).fit_ARX1_val);
fit_vs_ARX1_fresh  = col(@(n) Rep.(n).fit_ARX1_ref);
fit_ref_sim_saved  = col(@(n) get_or(M.(n), 'fit_ref_sim', NaN));
fit_vs_ARX1_val_ens_min = col(@(n) erng(n, 'fit_ARX1_val', @min));
fit_vs_ARX1_val_ens_max = col(@(n) erng(n, 'fit_ARX1_val', @max));
dc_deg_per_pwm     = col(@(n) Rep.(n).dc * to_deg);
dc_ratio           = col(@(n) Rep.(n).dc / Rep.ARX1.dc);
dc_ratio_ens_min   = col(@(n) erng(n, 'dc', @max) / Rep.ARX1.dc);   % DC gains are negative
dc_ratio_ens_max   = col(@(n) erng(n, 'dc', @min) / Rep.ARX1.dc);
p_dom              = col(@(n) Rep.(n).p_dom);
tau_dom_s          = col(@(n) Rep.(n).tau);
tau_dom_ens_min    = col(@(n) erng(n, 'tau', @min));
tau_dom_ens_max    = col(@(n) erng(n, 'tau', @max));
n_zeros_outside_uc = col(@(n) nnz(abs(Rep.(n).zeros) > 1));
gain_nyquist_dB    = col(@(n) Rep.(n).mag(end));
T = table(model, noise_factor, fit_val_sim, fit_val_sim_saved, fit_vs_ARX1_val, ...
    fit_vs_ARX1_val_ens_min, fit_vs_ARX1_val_ens_max, fit_vs_ARX1_fresh, fit_ref_sim_saved, ...
    dc_deg_per_pwm, dc_ratio, dc_ratio_ens_min, dc_ratio_ens_max, p_dom, tau_dom_s, ...
    tau_dom_ens_min, tau_dom_ens_max, n_zeros_outside_uc, gain_nyquist_dB);
disp(T);
if save_figs
    writetable(T, fullfile(out_dir, 'ARX_comparison_metrics.csv'));
    fprintf('Figures and ARX_comparison_metrics.csv written to %s\n', out_dir);
end
d1 = max(abs(fit_val_sim - fit_val_sim_saved));
d2 = max(abs(fit_vs_ARX1_fresh - fit_ref_sim_saved));
if d1 > 0.5 || d2 > 0.5
    warning(['Fits differ from the values saved in ARXn.mat (by up to %.1f and %.1f points). ' ...
        'Check that the validation run and its alignment are the ones used in Run_Bicopter_ARX_Models.'], d1, d2);
end

%% Fig. 6: the quality ladder (every model of the step 1 noise sweep)
% ARX_ladder.mat (written by step 1) holds ARX1 and every noise level x
% seed of the sweep. (a) simulation fit vs ARX1 on the fresh input and
% (b) DC gain relative to ARX1, both against the added noise: one dot per
% model, the line joins the representative model of each level, ARX2 and
% ARX3 (the named models) as diamonds. (c) step responses of ARX1 and the
% representatives of every other level, one blue from light (little noise)
% to dark (much noise), labelled at the line ends with the noise factor.
% Skipped with a message if ARX_ladder.mat is missing.
f_lad = fullfile(mdir, 'ARX_ladder.mat');
if ~isfile(f_lad)
    fprintf('No ARX_ladder.mat in %s: Fig. 6 skipped. Run step 1 with do_sweep = true.\n', mdir);
else
    LD  = load(f_lad);
    L   = LD.ladder(:);
    nf  = [L.noise_factor].';
    lv  = [L.level].';
    rep = [L.is_rep].';
    fitL = [L.fit_ref_sim].';
    dcL  = [L.dc_ratio].';
    tauL = -Ts ./ log([L.max_pole].');
    levels = unique(lv);
    n_lev  = numel(levels);
    n_per  = nnz(lv == levels(end));
    fprintf('Ladder: %d models (ARX1 + %d levels x %d seeds), %d unstable\n', ...
        numel(L), n_lev - 1, n_per, nnz(~[L.stable]));

    % Numbers per level, for a table in the paper
    vn = {'level','noise_factor','n_models','fit_vs_ARX1_mean','fit_vs_ARX1_min','fit_vs_ARX1_max', ...
          'dc_ratio_mean','dc_ratio_min','dc_ratio_max','tau_dom_mean_s'};
    lvl_tab = array2table(zeros(n_lev, numel(vn)), 'VariableNames', vn);
    for i = 1:n_lev
        kk = lv == levels(i);
        lvl_tab{i,:} = [levels(i), nf(find(kk, 1)), nnz(kk), mean(fitL(kk)), min(fitL(kk)), ...
            max(fitL(kk)), mean(dcL(kk)), min(dcL(kk)), max(dcL(kk)), mean(tauL(kk))];
    end
    disp(lvl_tab);
    if save_figs
        if ~isfolder(out_dir), mkdir(out_dir); end
        writetable(lvl_tab, fullfile(out_dir, 'ARX_ladder_levels.csv'));
    end

    lad_col  = [0.145 0.490 0.878];              % #257de0: the ladder is one series, one hue
    seed_col = tint(lad_col);
    fig6 = new_fig('ARX quality ladder', col2, 2.85);
    tl = tiledlayout(fig6, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    yq    = {fitL, dcL};
    ylabs = {'Simulation fit vs ARX1 [%]', 'DC gain / DC gain of ARX1'};
    ttl   = {'(a) Fit vs ARX1', '(b) DC gain'};
    for p = 1:2
        ax = nexttile(tl);  hold(ax, 'on');
        hs = scatter(ax, nf, yq{p}, 10, seed_col, 'filled');
        xr = nf(rep);  yr = yq{p}(rep);
        [xr, o] = sort(xr);  yr = yr(o);
        hr = plot(ax, xr, yr, '-o', 'Color', lad_col, 'LineWidth', lw, ...
            'MarkerSize', 3.5, 'MarkerFaceColor', lad_col);
        hn = gobjects(1, 2);
        for i = 2:3
            nm = names{i};
            if p == 1, yv = Rep.(nm).fit_ARX1_ref; else, yv = Rep.(nm).dc / Rep.ARX1.dc; end
            xv = get_or(M.(nm), 'noise_factor', NaN);
            hn(i-1) = plot(ax, xv, yv, 'd', 'MarkerFaceColor', C.(nm), ...
                'MarkerEdgeColor', 'w', 'MarkerSize', 6.5);          % white ring: it sits on the ladder line
            text(ax, xv, yv, ['   ' nm], 'VerticalAlignment', 'bottom');
        end
        xlim(ax, [-0.1, max(nf) + 0.15]);
        xlabel(ax, 'Added noise std / std(y)');
        ylabel(ax, ylabs{p});
        title(ax, ttl{p}, 'FontWeight', 'normal');
        if p == 1
            lg = legend(ax, [hs hr hn], {sprintf('Each model (%d noise seeds per level)', n_per), ...
                'Representative of each level', 'ARX2 (named model)', 'ARX3 (named model)'}, ...
                'NumColumns', 4, 'Box', 'off');
            lg.Layout.Tile = 'south';
        end
    end

    % (c) step responses: every other level keeps the shades distinguishable
    ax = nexttile(tl);  hold(ax, 'on');
    show_nf = [0.5 1 1.5 2 3];
    ramp = [132 185 243; 51 140 237; 35 112 205; 23 87 172; 14 61 126] / 255;   % light -> dark
    yline(ax, 0, '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 0.5);
    y_end = Rep.ARX1.step(end) * to_deg;
    plot(ax, t_st, Rep.ARX1.step * to_deg, '-', 'Color', C.ARX1, 'LineWidth', lw);
    text(ax, t_st(end), y_end, ' ARX1', 'VerticalAlignment', 'middle');
    for j = 1:numel(show_nf)
        kk = find(rep & abs(nf - show_nf(j)) < 1e-9, 1);
        if isempty(kk), continue; end
        ys = filter(L(kk).b, L(kk).a, u_step * ones(n_st, 1)) * to_deg;
        plot(ax, t_st, ys, '-', 'Color', ramp(min(j, size(ramp, 1)), :), 'LineWidth', lw);
        text(ax, t_st(end), ys(end), sprintf(' %.1f', show_nf(j)), 'VerticalAlignment', 'middle');
    end
    xlim(ax, [0, 1.17 * t_step]);
    xlabel(ax, 'Time [s]');
    ylabel(ax, sprintf('\\theta [deg], step u = +%g PWM', u_step));
    title(ax, '(c) Step, label = noise factor', 'FontWeight', 'normal');
    style_fig(fig6, font, fs);
    save_fig(fig6, out_dir, 'ARX_ladder', save_figs, png_dpi);
end

%% Fig. 7: the same models in the s-plane (to compare with continuous-time theory)
% The models stay discrete by design (Ts = 0.01 s); this only translates
% them. Every pole and zero z maps to s = ln(z)/Ts, so z = e^(s*Ts):
% inside the unit circle <-> left half-plane, the unit circle <-> the
% imaginary axis, z = 1 <-> s = 0. Roots on the negative real axis map to
% Im s = pi/Ts (the Nyquist frequency, 50 Hz) and have no low-order
% continuous counterpart.
% (a) poles and zeros of ARX1-3 inside s_win, right half-plane shaded
%     (a pole there would be unstable, a zero there is non-minimum phase).
% (b) each model's step response and the second-order model with dead time
%     K*wn^2*exp(-Td*s) / (s^2 + 2*zeta*wn*s + wn^2), same DC gain K, that
%     fits it best (least squares on the step response, fminsearch).
%     zeta > 1 means two real poles: then it is first order plus dead time.
% Writes ARX_splane.csv (one row per model) and ARX_splane_roots.csv
% (every pole and zero in both planes).
s_win = [-45 25 -65 65];          % axis limits of (a) [rad/s]: Re min, Re max, Im min, Im max
nmod = numel(names);
[z_dom_re, z_dom_im, s_dom_re, s_dom_im, wn_dom_rad_s, f_dom_Hz, zeta_dom, tau_dom_s, ...
    z_rhp, s_rhp_rad_s, f_rhp_Hz, n_zeros_rhp, K_deg_per_pwm, ...
    so2_wn_rad_s, so2_f_n_Hz, so2_zeta, so2_Td_s, so2_fit_pct] = deal(zeros(nmod, 1));
SP = struct();
Rc = cell(2*nmod, 1);
for i = 1:nmod
    nm = names{i};
    p  = Rep.(nm).poles(:);  z = Rep.(nm).zeros(:);
    sp = log(complex(p)) / Ts;
    sz = log(complex(z)) / Ts;
    [~, kd] = max(abs(p));                      % slowest pole (largest |z|)
    zd = complex(real(p(kd)), abs(imag(p(kd))));
    sd = log(zd) / Ts;
    zr = real(z(abs(imag(z)) < 1e-9 & real(z) > 1));   % real zeros right of z = 1
    if isempty(zr), zr = NaN; else, zr = min(zr); end  % the one closest to z = 1 matters most
    K  = Rep.(nm).dc;                           % DC gain [rad/PWM]
    [wn, zeta, Td, fit2] = so2_fit(Rep.(nm).step / u_step, K, Ts, abs(sd), -real(sd) / abs(sd));
    SP.(nm) = struct('sp', sp, 'sz', sz, 'K', K, 'wn', wn, 'zeta', zeta, 'Td', Td);

    z_dom_re(i) = real(zd);  z_dom_im(i) = imag(zd);
    s_dom_re(i) = real(sd);  s_dom_im(i) = imag(sd);
    wn_dom_rad_s(i) = abs(sd);  f_dom_Hz(i) = abs(sd) / (2*pi);
    zeta_dom(i) = -real(sd) / abs(sd);  tau_dom_s(i) = -1 / real(sd);
    z_rhp(i) = zr;  s_rhp_rad_s(i) = log(zr) / Ts;  f_rhp_Hz(i) = s_rhp_rad_s(i) / (2*pi);
    n_zeros_rhp(i) = nnz(real(sz) > 0);
    K_deg_per_pwm(i) = K * to_deg;
    so2_wn_rad_s(i) = wn;  so2_f_n_Hz(i) = wn / (2*pi);  so2_zeta(i) = zeta;
    so2_Td_s(i) = Td;  so2_fit_pct(i) = fit2;

    kinds = ["pole" "zero"];  rr = {p, z};  ss = {sp, sz};
    for j = 1:2
        nr = numel(rr{j});
        Rc{2*(i-1)+j} = table(repmat(string(nm), nr, 1), repmat(kinds(j), nr, 1), ...
            real(rr{j}), imag(rr{j}), abs(rr{j}), real(ss{j}), imag(ss{j}), ...
            abs(ss{j}), abs(ss{j}) / (2*pi), -real(ss{j}) ./ abs(ss{j}), ...
            'VariableNames', {'model', 'kind', 'z_re', 'z_im', 'z_abs', 's_re_rad_s', ...
            's_im_rad_s', 'wn_rad_s', 'f_n_Hz', 'zeta'});
    end
end
T7 = table(string(names).', K_deg_per_pwm, z_dom_re, z_dom_im, s_dom_re, s_dom_im, ...
    wn_dom_rad_s, f_dom_Hz, zeta_dom, tau_dom_s, z_rhp, s_rhp_rad_s, f_rhp_Hz, n_zeros_rhp, ...
    so2_wn_rad_s, so2_f_n_Hz, so2_zeta, so2_Td_s, so2_fit_pct, 'VariableNames', ...
    {'model', 'K_deg_per_pwm', 'z_dom_re', 'z_dom_im', 's_dom_re', 's_dom_im', ...
    'wn_dom_rad_s', 'f_dom_Hz', 'zeta_dom', 'tau_dom_s', 'z_rhp', 's_rhp_rad_s', 'f_rhp_Hz', ...
    'n_zeros_rhp', 'so2_wn_rad_s', 'so2_f_n_Hz', 'so2_zeta', 'so2_Td_s', 'so2_fit_pct'});
R7 = sortrows(vertcat(Rc{:}), {'model', 'kind', 'wn_rad_s'});
fprintf('\nThe models in the s-plane (s = ln(z)/Ts); so2_* = best second-order model with dead time:\n');
disp(T7);
if save_figs
    if ~isfolder(out_dir), mkdir(out_dir); end
    writetable(T7, fullfile(out_dir, 'ARX_splane.csv'));
    writetable(R7, fullfile(out_dir, 'ARX_splane_roots.csv'));
end

fig7 = new_fig('ARX models in the s-plane', col2, 2.75);
tl = tiledlayout(fig7, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% (a) poles and zeros near the origin
ax = nexttile(tl);  hold(ax, 'on');
patch(ax, [0 s_win(2) s_win(2) 0], s_win([3 3 4 4]), C.exc, 'EdgeColor', 'none');
xline(ax, 0, '-', 'Color', [0.55 0.55 0.55], 'LineWidth', 0.5);
yline(ax, 0, ':', 'Color', [0.7 0.7 0.7]);
inwin = @(s) real(s) >= s_win(1) & real(s) <= s_win(2) & imag(s) >= s_win(3) & imag(s) <= s_win(4);
n_off = zeros(1, nmod);
for i = 1:nmod
    nm = names{i};
    plot(ax, real(SP.(nm).sp), imag(SP.(nm).sp), 'x', 'Color', C.(nm), 'MarkerSize', 6, 'LineWidth', 1);
    plot(ax, real(SP.(nm).sz), imag(SP.(nm).sz), 'o', 'Color', C.(nm), 'MarkerSize', 4.5, 'LineWidth', 0.8);
    n_off(i) = nnz(~inwin(SP.(nm).sp)) + nnz(~inwin(SP.(nm).sz));
end
axis(ax, s_win);
xlabel(ax, 'Re s [rad/s]');  ylabel(ax, 'Im s [rad/s]');
title(ax, '(a) Poles and zeros, s = ln(z)/T_s', 'FontWeight', 'normal');
text(ax, 0.03, 0.96, '\times pole   \circ zero', 'Units', 'normalized', 'VerticalAlignment', 'top');
text(ax, 0.97, 0.96, {'right half-plane:', 'poles unstable,', 'zeros non-minimum phase'}, ...
    'Units', 'normalized', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top');
text(ax, 0.03, 0.04, sprintf('Off the plot (%s): %d / %d / %d', strjoin(names, ' / '), n_off), ...
    'Units', 'normalized', 'VerticalAlignment', 'bottom');

% (b) step responses and their second-order fits
ax = nexttile(tl);  hold(ax, 'on');
yline(ax, 0, '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 0.5);
h7 = gobjects(1, 2*nmod);  l7 = cell(1, 2*nmod);
for i = 1:nmod
    nm = names{i};  S = SP.(nm);
    h7(2*i-1) = plot(ax, t_st, Rep.(nm).step * to_deg, LS.(nm), 'Color', C.(nm), 'LineWidth', lw);
    y2 = so2_step(S.K, S.wn, S.zeta, S.Td, Ts, n_st) * u_step * to_deg;
    h7(2*i) = plot(ax, t_st, y2, ':', 'Color', C.(nm), 'LineWidth', lw + 0.4);
    l7{2*i-1} = nm;
    l7{2*i}   = sprintf('fit: \\omega_n = %.1f, \\zeta = %.2f, T_d = %.2f s', S.wn, S.zeta, S.Td);
end
xlim(ax, [0 t_step]);
xlabel(ax, 'Time [s]');
ylabel(ax, sprintf('\\theta [deg], step u = +%g PWM', u_step));
title(ax, '(b) Step response and second-order fit (\omega_n in rad/s)', 'FontWeight', 'normal');
lg = legend(ax, h7, l7, 'NumColumns', nmod, 'Box', 'off');   % fills column by column: model above its fit
lg.Layout.Tile = 'south';
style_fig(fig7, font, fs);
save_fig(fig7, out_dir, 'ARX_splane', save_figs, png_dpi);

%% Local functions
function S = model_responses(a, b, Ts, z_val, u_ref, y1_val, y1_ref, n_st, u_step, w, ph_ref)
    % Every quantity the figures need, for one ARX model A(q) y = B(q) u.
    a = a(:).';  b = b(:).';
    S.step = filter(b, a, u_step * ones(n_st, 1));
    H = arx_freq(a, b, w);
    S.mag = 20*log10(abs(H));
    ph = unwrap(angle(H)) * 180/pi;
    S.ph = ph - 360 * round((ph(1) - ph_ref) / 360);   % same 360-deg branch as ARX1
    [yh, fit] = compare(z_val, make_idpoly(a, b, Ts), Inf);
    S.ycmp = yh.OutputData;
    S.fit_val = first_fit(fit);
    S.ysim = filter(b, a, z_val.InputData);
    S.fit_ARX1_val = nrmse_fit(S.ysim, y1_val);
    S.fit_ARX1_ref = nrmse_fit(filter(b, a, u_ref), y1_ref);
    S.dc = sum(b) / sum(a);
    S.poles = roots(a);
    S.zeros = roots(b(find(b ~= 0, 1):end));
    S.p_dom = max(abs(S.poles));
    S.tau = -Ts / log(S.p_dom);
end

function H = arx_freq(a, b, w)
    % B(e^jw)/A(e^jw) for B(q) = b0 + b1 q^-1 + ..., A(q) = 1 + a1 q^-1 + ...
    zi = exp(-1i * w(:));
    H = polyval(fliplr(b(:).'), zi) ./ polyval(fliplr(a(:).'), zi);
end

function g = make_idpoly(a, b, Ts)
    % Leading zeros in b give the delay (nk = 1 here). The noise variance
    % does not matter for simulation.
    g = idpoly(a(:).', b(:).', 1, 1, 1, 1, Ts);
    g.InputName = {'u'};
    g.OutputName = {'theta'};
end

function h = draw_band(ax, x, Y, y_rep, col, kind, n_std, alpha)
    % Shaded band over the ensemble members (one column of Y per member).
    x = x(:);
    if strcmp(kind, 'std')
        s  = std(Y, 0, 2);
        lo = y_rep(:) - n_std * s;
        hi = y_rep(:) + n_std * s;
    else
        lo = min(Y, [], 2);
        hi = max(Y, [], 2);
    end
    h = fill(ax, [x; flipud(x)], [lo; flipud(hi)], col, 'EdgeColor', 'none', 'FaceAlpha', alpha);
end

function c = tint(c)
    c = c + (1 - c) * 0.55;               % lighter shade of a series colour
end

function fig = new_fig(name, w, h)
    fig = figure('Name', name, 'Color', 'w', 'WindowStyle', 'normal', 'Units', 'inches');
    fig.Position(3:4) = [w h];
    fig.UserData = struct('paper_size', [w h]);
    light_theme(fig);
end

function sz = paper_size(fig)
    % exportgraphics saves a figure at its on-screen size. A docked or
    % maximised window gives a far too large figure with tiny text, so put
    % the paper size from new_fig back before saving. Only touch what is
    % wrong: an undocked window of the right size is left alone.
    sz = [];
    if ~(isstruct(fig.UserData) && isfield(fig.UserData, 'paper_size')), return; end
    sz = fig.UserData.paper_size;
    if ~strcmp(fig.WindowStyle, 'normal'), fig.WindowStyle = 'normal'; end
    if ~strcmp(fig.Units, 'inches'), fig.Units = 'inches'; end
    if any(abs(fig.Position(3:4) - sz) > 0.01), fig.Position(3:4) = sz; end
end

function light_theme(fig)
    % Paper figures are always light, also when MATLAB uses its dark theme
    % (R2025a and newer). Older releases have no theme(): nothing to do.
    try
        theme(fig, 'light');
    catch
    end
end

function style_fig(fig, font, fs)
    ink = [0.15 0.15 0.15];               % text and axis colour, fixed so a dark theme cannot change it
    set(fig, 'Color', 'w');
    set(findall(fig, '-property', 'FontName'), 'FontName', font);
    set(findall(fig, '-property', 'FontSize'), 'FontSize', fs);
    ax = findall(fig, 'Type', 'axes');
    set(ax, 'Box', 'on', 'LineWidth', 0.5, 'XGrid', 'on', 'YGrid', 'on', ...
        'GridAlpha', 0.12, 'MinorGridAlpha', 0.06, 'Layer', 'top', 'TickLength', [0.015 0.015], ...
        'Color', 'w', 'XColor', ink, 'YColor', ink, 'GridColor', ink, 'MinorGridColor', ink);
    for a = ax(:).'
        set([a.Title a.XLabel a.YLabel], 'Color', ink);
    end
    set(findall(fig, 'Type', 'text'), 'Color', ink);
    set(findall(fig, 'Type', 'legend'), 'Color', 'w', 'TextColor', ink);
end

function save_fig(fig, out_dir, name, do_save, dpi)
    % PDF + PNG of one figure. A figure that cannot be saved gives a warning
    % instead of an error, so the other figures and the CSV files are still
    % written. Tries exportgraphics on the figure, then on its tiled layout,
    % then print() at the paper size.
    if ~do_save, return; end
    if ~isfolder(out_dir), mkdir(out_dir); end
    if ~isgraphics(fig, 'figure')
        warning('%s: the figure window was closed before it was saved. Leave the windows open until the script ends.', name);
        return
    end
    sz = paper_size(fig);
    drawnow;
    f_pdf = fullfile(out_dir, [name '.pdf']);
    f_png = fullfile(out_dir, [name '.png']);
    targets = {fig};
    tl = findobj(fig, '-depth', 1, 'Type', 'tiledlayout');
    if isscalar(tl), targets{end+1} = tl; end
    msg = '';
    for k = 1:numel(targets)
        try
            exportgraphics(targets{k}, f_pdf, 'ContentType', 'vector', 'BackgroundColor', 'white');
            exportgraphics(targets{k}, f_png, 'Resolution', dpi, 'BackgroundColor', 'white');
            if k > 1, fprintf('%s: saved from its tiled layout (exportgraphics on the figure failed: %s)\n', name, msg); end
            return
        catch err
            if isempty(msg), msg = err.message; end
        end
        if ~isgraphics(fig, 'figure'), break; end
    end
    if ~isgraphics(fig, 'figure')
        warning('%s not saved: the figure was deleted during export (%s).', name, msg);
        return
    end
    % Last resort: print() with the paper set to the figure size
    try
        if isempty(sz), fig.Units = 'inches'; sz = fig.Position(3:4); end
        set(fig, 'PaperUnits', 'inches', 'PaperSize', sz, 'PaperPositionMode', 'manual', ...
            'PaperPosition', [0 0 sz], 'InvertHardcopy', 'off');
        try
            print(fig, f_pdf, '-dpdf', '-vector');      % R2021b and newer
        catch
            print(fig, f_pdf, '-dpdf', '-painters');    % older releases
        end
        print(fig, f_png, '-dpng', sprintf('-r%d', dpi));
        fprintf('%s: saved with print() (exportgraphics failed: %s)\n', name, msg);
    catch err
        warning('%s not saved. exportgraphics: %s | print: %s', name, msg, err.message);
    end
end

function d = first_dir_with(dirs, fname)
    for i = 1:numel(dirs)
        if isfile(fullfile(dirs{i}, fname)), d = dirs{i}; return; end
    end
    error('%s not found in: %s', fname, strjoin(dirs, ', '));
end

function f = pick_val_file(val_file, M1, dirs)
    % The run named in ARX1.info.file_val if it can be found, else the
    % newest openloop_VAL_*.mat in the data folders.
    if strlength(string(val_file)) > 0
        f = char(val_file);
        assert(isfile(f), 'Validation file not found: %s', f);
        return
    end
    want = '';
    if isfield(M1, 'info') && isfield(M1.info, 'file_val')
        want = regexprep(char(M1.info.file_val), '^.*[\\/]', '');   % file name only
    end
    if ~isempty(want)
        for i = 1:numel(dirs)
            if isfile(fullfile(dirs{i}, want)), f = fullfile(dirs{i}, want); return; end
        end
    end
    L = [];
    for i = 1:numel(dirs)
        if isfolder(dirs{i}), L = [L; dir(fullfile(dirs{i}, 'openloop_VAL_*.mat'))]; end %#ok<AGROW>
    end
    assert(~isempty(L), 'No openloop_VAL_*.mat in: %s', strjoin(dirs, ', '));
    [~, j] = max([L.datenum]);
    f = fullfile(L(j).folder, L(j).name);
    if ~isempty(want)
        warning('%s (the run the models were scored on) not found. Using %s.', want, L(j).name);
    end
end

function [u_app, AL] = applied_input(u, en)
    % Same as in Run_Bicopter_ARX_Models: input applied by the rig at each
    % logged step. en = 1: the next input sample. en = 0: motors off (u = 0).
    u = u(:);  en = en(:) ~= 0;  n = numel(u);
    assert(numel(en) == n, 'en and u have different lengths.');
    if all(en)
        warning('en is 1 for the whole log. Assuming the usual 1-sample offset.');
        en = [true(n-1, 1); false];
    end
    if ~en(end)
        c = n - sum(en);
    else
        c = 1;
        warning('Run did not reach the end of the input. Assuming the usual 1-sample offset.');
    end
    idx = c + cumsum(en);
    assert(c >= 1 && max(idx(en)) <= n, 'Cannot line up input and output. Check the run.');
    u_app = zeros(n, 1);
    u_app(en) = u(idx(en));
    AL.c = c;
    AL.last = find(en, 1, 'last');
    AL.dropouts = nnz(~en(1:AL.last));
end

function v = ens_stat(Mem, has_ens, nm, fld, fun)
    if has_ens.(nm), v = fun([Mem.(nm).(fld)]); else, v = NaN; end
end

function v = get_or(S, fld, default)
    if isfield(S, fld), v = double(S.(fld)); else, v = default; end
end

function f = first_fit(f)
    if iscell(f), f = f{1}; end
    f = double(f(1));
end

function [wn, zeta, Td, fit] = so2_fit(y, K, Ts, wn0, zeta0)
    % Second-order model with dead time, K*wn^2*exp(-Td*s)/(s^2 + 2*zeta*wn*s + wn^2),
    % fitted to the unit step response y by least squares (fminsearch).
    % Searched as log(wn), log(zeta) and |Td|, so all three stay positive.
    y = y(:);  n = numel(y);
    cost = @(q) sum((y - so2_step(K, exp(q(1)), exp(q(2)), abs(q(3)), Ts, n)).^2);
    opt = optimset('TolX', 1e-8, 'TolFun', 1e-14, 'MaxFunEvals', 4e4, 'MaxIter', 2e4, 'Display', 'off');
    q = fminsearch(cost, [log(wn0) log(max(zeta0, 0.05)) 0.05], opt);
    wn = exp(q(1));  zeta = exp(q(2));  Td = abs(q(3));
    fit = nrmse_fit(so2_step(K, wn, zeta, Td, Ts, n), y);
end

function y = so2_step(K, wn, zeta, Td, Ts, n)
    % Unit step response of K*wn^2*exp(-Td*s)/(s^2 + 2*zeta*wn*s + wn^2) at
    % t = (0:n-1)*Ts. Exact at the samples (zero-order hold is exact for a
    % step); the dead time by linear interpolation.
    Ac = [0 1; -wn^2 -2*zeta*wn];  Bc = [0; K*wn^2];
    E  = expm([Ac Bc; zeros(1, 3)] * Ts);
    Ad = E(1:2, 1:2);  Bd = E(1:2, 3);
    x  = zeros(2, 1);  y0 = zeros(n, 1);
    for k = 1:n
        y0(k) = x(1);
        x = Ad*x + Bd;
    end
    t = (0:n-1).' * Ts;
    y = interp1(t, y0, t - Td, 'linear', 0);
end

function f = nrmse_fit(y_hat, y_ref)
    f = 100 * (1 - norm(y_ref - y_hat) / norm(y_ref - mean(y_ref)));
end

function root = repo_root()
% Repo root: the folder that holds setup_paths.m and 1_ARX_identification/.
% Looked for from this file's folder, then the file open in the editor,
% then the current folder, so the script runs with any current folder
% (Run button, Run Section or typed in the Command Window).
    starts = {fileparts(mfilename('fullpath'))};
    try
        starts{end+1} = fileparts(matlab.desktop.editor.getActiveFilename);
    catch
    end
    starts{end+1} = pwd;
    for i = 1:numel(starts)
        d = starts{i};
        for up = 0:2
            if ~isempty(d) && isfile(fullfile(d, 'setup_paths.m')) ...
                    && isfolder(fullfile(d, '1_ARX_identification'))
                root = d;
                return
            end
            d = fileparts(d);
        end
    end
    error(['Cannot find the repo (the folder with setup_paths.m). Open the ' ...
        'script from the repo, or make the repo root the current folder.']);
end
