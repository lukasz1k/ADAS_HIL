%% Inicjalizacja parametrów cyfrowego bliźniaka pojazdu i scenariusza Hardware-In-the-Loop
clear hil_udp_io; % Reset persistent UDP socket przed nową symulacją

% --- Parametry fizyczne pojazdu --- (wg R. Rajamani, wzór 4.1, str. 88)
m      = 1500.0; % [kg]     - masa całkowita pojazdu własnego
g      = 9.81;   % [m/s^2]  - przyspieszenie ziemskie
rho    = 1.225;  % [kg/m^3] - gęstość powietrza
Cd     = 0.29;   % [-]      - współczynnik oporu aerodynamicznego
Af     = 2.2;    % [m^2]    - powierzchnia czołowa
v_wind = 0.0;    % [m/s]    - prędkość wiatru czołowego
fr     = 0.015;  % [-]      - współczynnik oporu toczenia opon
tau_a  = 0.25;   % [s]      - stała czasowa dolnej warstwy układu wykonawczego

% --- Warunki początkowe i scenariusz wzniesienia ---
v0_ego          = 20.0; % [m/s] - prędkość początkowa ego (72 km/h)
d0              = 60.0; % [m]   - dystans początkowy
grade_step_time = 20.0; % [s]   - chwila wjazdu na wzniesienie
grade_pct_val   = 6.0;  % [%]   - nachylenie drogi (6% = realistyczna autostrada)

% --- Opis pod wykres w plot_hil_results.m ---
scenario_title = sprintf('Wjazd na wzniesienie %.0f%% (v_{lead} = 20 m/s)', grade_pct_val);

fprintf('[INIT] Załadowano parametry pojazdu (m = %.0f kg, tau_a = %.2f s) | Scenariusz: %s\n', ...
        m, tau_a, scenario_title);
