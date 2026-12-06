function S = sloshParams(R, h, liquid, nModes)
%SLOSHPARAMS  Linear potential-flow slosh modes of an upright cylinder.
%
%   S = sloshParams(R, h, liquid, nModes)
%     R      inner radius of the cup              [m]
%     h      liquid fill depth                     [m]
%     liquid struct with .rho [kg/m^3], .nu [m^2/s], optional .zeta (override)
%     nModes number of antisymmetric (m = 1) modes kept (1..5)
%
%   Free surface (cup frame, r,theta polar):
%       eta(r,th,t) = sum_n  psi_n(r) * ( a_n(t) cos th + b_n(t) sin th )
%       psi_n(r)    = J1(xi_n r/R) / J1(xi_n)        (=1 at the wall)
%   so a_n, b_n are the wall-elevation amplitudes of mode n.
%
%   Each modal coordinate obeys (derived from the linearised Bernoulli +
%   kinematic free-surface conditions in the accelerating tank frame):
%
%     a_n'' + 2 zeta_n w_n a_n' + kap_n f_z(t) a_n = - kap_n c_n f_x(t)
%
%       kap_n = k_n tanh(k_n h),   k_n = xi_n / R
%       c_n   = 2R / (xi_n^2 - 1)              (Fourier-Bessel weight of x)
%       w_n   = sqrt(g kap_n)                  natural frequency
%       f     = specific force in the cup frame  = R'(a_cup + g z_hat)
%
%   Static check: constant f_x gives eta = -x f_x/g (tilted plane). Varying
%   f_z (vertical acceleration) modulates the stiffness (parametric term).
%
%   Damping: Stokes boundary-layer estimate (Mikishev / Dodge, NASA SwRI
%   "The New Dynamic Behavior of Liquids in Moving Containers", 2000)
%     zeta = 0.79 sqrt(nu) R^-3/4 g^-1/4 [1 + 0.318/sinh(1.84h/R) *
%                                         (1 + (1-h/R)/cosh(1.84h/R))]
%   applied to every mode. Real cups (contact line, meniscus) are usually a
%   bit more damped -> set liquid.zeta to override.

g   = 9.81;
xiAll = [1.841184 5.331443 8.536316 11.706005 14.863589];   % J1'(xi)=0
xi  = xiAll(1:nModes);
k   = xi / R;
kap = k .* tanh(k*h);
c   = 2*R ./ (xi.^2 - 1);
w   = sqrt(g*kap);

if isfield(liquid,'zeta') && ~isempty(liquid.zeta)
    zeta = liquid.zeta * ones(1,nModes);
else
    hr   = h/R;
    z1   = 0.79*sqrt(liquid.nu)*R^(-3/4)*g^(-1/4) * ...
           (1 + 0.318/sinh(1.84*hr)*(1 + (1-hr)/cosh(1.84*hr)));
    zeta = z1 * ones(1,nModes);
end

% equivalent pendulum/spring masses (for reference / reporting)
mLiq = liquid.rho*pi*R^2*h;
mn   = mLiq * 2*tanh(xi*h/R) ./ (xi.*(xi.^2-1)*h/R);

S = struct('R',R,'h',h,'g',g,'xi',xi,'k',k,'kap',kap,'c',c,'w',w, ...
           'f',w/(2*pi),'zeta',zeta,'mLiquid',mLiq,'mSlosh',mn,'n',nModes);
end
