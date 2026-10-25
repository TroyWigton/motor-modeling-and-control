function T = pmsm_build_tables(P, opts)
%PMSM_BUILD_TABLES Generate the MTPA and field-weakening lookup tables (Guide B.4).
%   T = pmsm_build_tables(P) returns
%     T.MTPA_Te_bp, T.MTPA_id, T.MTPA_iq    1-D MTPA table, breakpoints are torque (Section 7.2)
%     T.FW_Te_bp, T.FW_we_bp, T.FW_ID, T.FW_IQ    2-D feasible-region table (Section 8.4, Option A)
%   Rows of FW_ID/FW_IQ follow torque, columns follow electrical speed.
%
%   Name-value options: 'WeMax' (rad/s, default 5000), 'NTe' and 'NWe' (grid sizes, 61).
arguments
    P (1,1) struct
    opts.WeMax (1,1) double = 5000
    opts.NTe (1,1) double = 61
    opts.NWe (1,1) double = 61
end
p        = P.Plant.p;       lambda_m = P.Plant.lambda_m;
Ld       = P.Plant.Ld;      Lq       = P.Plant.Lq;
Imax     = P.Sup.Imax;      Vlim     = P.Sup.kv*P.Sup.Vdc/sqrt(3);

%% MTPA (closed form, Section 7.2)
Is   = linspace(0, Imax, 201);
dL   = Lq - Ld;
id_m = lambda_m/(4*dL) - sqrt(lambda_m^2/(16*dL^2) + Is.^2/2);
iq_m = sqrt(max(Is.^2 - id_m.^2, 0));
Te_m = 1.5*p*(lambda_m*iq_m + (Ld - Lq).*id_m.*iq_m);
T.MTPA_Te_bp = Te_m;
T.MTPA_id    = id_m;
T.MTPA_iq    = iq_m;

%% Feasible-region table (Option A): minimum current that meets the torque inside both limits
we_grid = linspace(0, opts.WeMax, opts.NWe);
Te_grid = linspace(0, Te_m(end), opts.NTe);
[id_g, iq_g] = meshgrid(-Imax:0.5:0, 0:0.5:Imax);
inside_I = (id_g.^2 + iq_g.^2) <= Imax^2;
Te_g     = 1.5*p*(lambda_m*iq_g + (Ld - Lq)*id_g.*iq_g);
mag      = id_g.^2 + iq_g.^2;

ID = zeros(numel(Te_grid), numel(we_grid));
IQ = ID;
for j = 1:numel(we_grid)
    r  = Vlim / max(we_grid(j), 1e-3);                  % radius of the voltage ellipse (V*s)
    ok = inside_I & ((Ld*id_g + lambda_m).^2 + (Lq*iq_g).^2 <= r^2);
    for i = 1:numel(Te_grid)
        cand = ok & (Te_g >= Te_grid(i));
        if any(cand(:))
            m = mag;  m(~cand) = inf;
            [~, k] = min(m(:));                         % smallest current that gives the torque
        else
            Tq = Te_g;  Tq(~ok) = -inf;
            [~, k] = max(Tq(:));                        % unreachable: best available torque
        end
        ID(i,j) = id_g(k);  IQ(i,j) = iq_g(k);
    end
end
T.FW_Te_bp = Te_grid;
T.FW_we_bp = we_grid;
T.FW_ID    = ID;
T.FW_IQ    = IQ;
end
