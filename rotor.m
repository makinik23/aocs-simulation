omega = 55.50;

R = 3.84;

U_max = 52.50;

rotor_tip_speed = omega * R; % dobrze szacować za pomocą 200 m/s

miu = U_max / rotor_tip_speed; % a tutaj 0.3 to rozsądne przybliżenie, a dla wyczynowych nawet 0.6

r_0 = 0.5 * miu * R;

area_ratio = 1 / 4 * miu * miu; % zazwyczaj 2-3 %, przynajmniej na zajęciach

azimuth_90 = rotor_tip_speed + U_max;

Ma = azimuth_90 / 330;

%%% Teoria strumieniowaaaaaaa

% Estimate the induced velocity using momentum theory

mass = 622;

g = 9.80665;

airDensity = 1.293;

rotorArea = pi * R^2;

thrustEstimate = mass * g; % Hovering

inducedVelocity = sqrt(thrustEstimate / (2 * airDensity * rotorArea)); % 10 m/s to dobre, zgrubne przybliżenie.

fprintf('Induced velocity: %.3f m/s\n', inducedVelocity);

fprintf('thrust: %.3f N\n', thrustEstimate);

% Power induced in hovering and radio of induced velocity while raising to

% induced velocity while hovering

climbing_velocity = 5.08;

inducedVelocityClimb = -(climbing_velocity / 2) + ...
    sqrt((climbing_velocity / 2)^2 + inducedVelocity^2);

powerInducedHover = thrustEstimate * inducedVelocity;

powerInducedClimb = thrustEstimate * inducedVelocityClimb;

velocityRatio = inducedVelocityClimb / inducedVelocity;

powerClimb = thrustEstimate * climbing_velocity;

totalPower = powerInducedClimb + powerClimb;

fprintf('Climb power: %.3f W\n', powerClimb);

fprintf('Total climb power: %.3f W\n', totalPower);

fprintf('Climbing induced velocity: %.3f m/s\n', inducedVelocityClimb);

fprintf('Hover induced power: %.3f W\n', powerInducedHover);

fprintf('Climb induced power: %.3f W\n', powerInducedClimb);

fprintf('Velocity ratio: %.3f\n', velocityRatio);

% Induced velocity for Vortex Ring State and autorotation. Decend velocity for

% autorotation

% v_i / v_h = 1.5;

% autorotation = 1.7;

vortexRingVelocity = 1.5 * inducedVelocity;

autorotationVelocity = 1.7 * inducedVelocity;

fprintf('Vortex ring state velocity: %.3f m/s\n', vortexRingVelocity);

fprintf('Autorotation induced velocity: %.3f m/s\n', autorotationVelocity);

fprintf('Autorotation descend velocity: %.3f m/s\n', -autorotationVelocity);

% opadanie po prostu z minusem xddd

% Thrust increase estimate

h = 2.72;

thrust = thrustEstimate / (1 - (R / (4 * h))^2);

thrustIncreasePercentage = 100 * (thrust - thrustEstimate) / thrustEstimate;

fprintf('Ground-effect thrust: %.3f N\n', thrust);

fprintf('Thrust increase near ground: %.2f %%\n', thrustIncreasePercentage);

b = 2;
rho = 1.293;

% Calculate thrust coefficient while hovering using the simplest method from classes.

C_T = thrustEstimate / ((omega * R)^2 * rotorArea * rho);

fprintf('Thrust coeff: %.3f\n', C_T);

B = 1 - 1 / b * sqrt(C_T / 2);

fprintf('Loss coefficient B: %.3f\n', B);

% Calculate the loss coeff using Johnson-Payne model.

lambda = (inducedVelocityClimb + climbing_velocity) / (omega * R);

B_jp = 1 - lambda / sqrt(2);

fprintf("Loss coefficient using the Johnson-Payne model: %0.3f\n", B_jp);

% Induced power, (hovering means B, climbing means B_jp).
% TODO.


% Wspołczynnik wypełnienie wirnika i współczynnik Mocy profilowej wirnika.

c = 0.18;
C_d = 0.012;

sigma = b * c / (pi * R);

fprintf('Rotor solidity sigma: %.3f\n', sigma);

% Estimate profile power coefficient and rotor profile power.

C_P0 = sigma * C_d / 8;
profilePower = C_P0 * rho * rotorArea * (omega * R)^3;

fprintf('Rotor profile power (alternative): %.3f W\n', profile2);

fprintf('Profile power coefficient: %.6f\n', C_P0);
fprintf('Rotor profile power: %.3f W\n', profilePower);


% Wsp. jakości wirnika

M = (mass * g * inducedVelocity) / (mass * g * inducedVelocity + profilePower);

fprintf('Rotor figure of merit: %.3f\n', M);

% Inertia and static moment

mass_blade = 11.79;

I_b = R^2 * mass_blade / 3;
S_b = mass_blade * R / 2;

fprintf('Blade inertia: %.3f kg*m^2\n', I_b);
fprintf('Blade static moment: %.3f kg*m\n', S_b);

% Dowód ze nie ma sensu uwzględniać siły ciężkości w analizie wahań.

M_g = g * S_b;
M_o = omega^2 * I_b;

Beta = atan(M_g/ M_o);
fprintf('Blade flapping angle: %.3f degrees\n', rad2deg(Beta));

% Lock's number, 5 - 10 zakres.

a = 5.7;
gamma = airDensity * a * R^4 / I_b * c;

fprintf('Lock''s number: %.3f\n', gamma);