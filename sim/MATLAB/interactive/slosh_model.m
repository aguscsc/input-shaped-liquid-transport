function m = slosh_model(p)
%SLOSH_MODEL  Constants of the slosh mode-1 oscillator.
%
%   m = slosh_model(p) uses the container and liquid in p (see params.m)
%   and returns a struct m with:
%     m.k1      wavenumber of mode 1                     [1/m]
%     m.kappa1  k1*tanh(k1*h)                            [1/m]
%     m.w1      natural frequency of mode 1              [rad/s]
%     m.f1      natural frequency of mode 1              [Hz]
%     m.T1      period of mode 1                         [s]
%     m.c1      share of the tilt line x that is mode 1  [m]
%     m.Gamma1  forcing gain = kappa1*c1                 [-]
%
%   The oscillator (A = elevation of the surface AT THE WALL, theta = 0):
%       A'' + 2*zeta*w1*A' + w1^2*A = -Gamma1 * a_x(t)
%   with w1^2 = g*kappa1 (derived for the 2D tank, same form for the cylinder).

    % Wavenumber: how many "wiggles" fit across the container.
    % 2D tank: k = pi/L.  Cylinder: k = xi1/R (xi1 = first zero of J1').
    m.k1 = p.xi1 / p.R;

    % Dispersion relation: gravity is the spring, tanh is the depth effect.
    m.kappa1 = m.k1 * tanh(m.k1 * p.h);
    m.w1     = sqrt(p.g * m.kappa1);

    % Same thing in Hz and as a period (handy for ZVD later).
    m.f1 = m.w1 / (2*pi);
    m.T1 = 1 / m.f1;

    % --- Forcing (Step 7) -------------------------------------------------
    % The arm pushes the surface towards the tilted line x = r*cos(theta).
    % Written as a Fourier-Bessel series, r = sum c_n * J1(k_n r)/J1(xi_n),
    % the mode-1 coefficient is c1 = 2R/(xi1^2 - 1)   (slosh_theory.tex).
    % Mode shapes are normalised to 1 at the wall, so c1 is "how much of the
    % wall tilt belongs to mode 1": c1 = 0.837*R, i.e. mode 1 carries ~84 %.
    m.c1 = 2 * p.R / (p.xi1^2 - 1);

    % Gain from the arm's acceleration to the mode (the Gamma_n of the notes).
    % Same algebra as Step 6, with the extra c1*a_x term in rule 4.
    m.Gamma1 = m.kappa1 * m.c1;
end
