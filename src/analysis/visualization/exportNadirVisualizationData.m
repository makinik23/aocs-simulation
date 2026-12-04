function data = exportNadirVisualizationData(out, AOCS, outputFile, sampleTime_s)
% Description:
%   Exports physical attitude in the true local nadir frame for a 3D viewer.
%   D has +z toward Earth, -y along orbit normal, and +x along-track.
%   rotation_DB maps body vectors into D; each row stores nine row-major values.
%
% Arguments:
%   out - Simulink.SimulationOutput with physical quaternion and orbit logs.
%   AOCS - Configuration belonging to that result.
%   outputFile - Destination JSON file.
%   sampleTime_s - Optional visualization sampling interval, default 1 s.
%
% Outputs:
%   data - Viewer data; rendering interpolation does not change the simulation.

if nargin < 4
    sampleTime_s = 1;
end
validateattributes(sampleTime_s, {'double'}, {'scalar','real','finite','positive'});
q = out.logsout.get('q_be').Values;
time = double(q.Time(:));
t = (time(1):sampleTime_s:time(end)).';
if t(end) < time(end)
    t(end+1) = time(end);
end
quaternion = loggedSignalMatrix(q.Data, 4, 'q_be');
for k = 2:size(quaternion, 1)
    if dot(quaternion(k-1,:), quaternion(k,:)) < 0
        quaternion(k,:) = -quaternion(k,:);
    end
end
quaternion = interp1(time, quaternion, t, 'linear');
quaternion = quaternion ./ vecnorm(quaternion, 2, 2);
position = sampledSignal(out, 'r_I_m', 3, t, 'linear');
velocity = sampledSignal(out, 'v_I_m_s', 3, t, 'linear');
rotation = zeros(numel(t), 9);
attitudeError = zeros(numel(t), 1);
nadirError = zeros(numel(t), 1);
for k = 1:numel(t)
    r = position(k,:).'; v = velocity(k,:).';
    h = cross(r, v);
    assert(norm(r) > 0 && norm(h) > 0, 'Undefined local orbital frame.');
    z_D_I = -r / norm(r);
    y_D_I = -h / norm(h);
    x_D_I = cross(y_D_I, z_D_I);
    C_DI = [x_D_I.'; y_D_I.'; z_D_I.'];
    C_BI = quat2dcm(quaternion(k,:));
    R_DB = C_DI * C_BI.';
    assert(norm(R_DB.'*R_DB-eye(3),'fro') < 1e-10 && det(R_DB)>0);
    rotation(k,:) = reshape(R_DB.', 1, 9);
    attitudeError(k) = acosd(min(1,max(-1,(trace(R_DB)-1)/2)));
    nadirError(k) = acosd(min(1,max(-1,R_DB(3,3))));
end
data = struct('schema', 'nadir-3d/v1', 'time_s', t, ...
    'rotation_DB', rotation, 'attitude_error_deg', attitudeError, ...
    'nadir_error_deg', nadirError, ...
    'control_active', logical(sampledSignal(out,'control_active',1,t,'previous')), ...
    'body_dimensions_m', AOCS.Spacecraft.Dimensions_m(:).');
data.metadata = struct('frame', 'True orbital D: x along-track, y negative orbit normal, z nadir', ...
    'rotation', 'v_D = R_DB * v_B; row-major flattened matrices', ...
    'source', 'Physical Simulink q_be, r_I_m and v_I_m logs', ...
    'solver', AOCS.Sim.Solver, 'relative_tolerance', AOCS.Sim.RelTol, ...
    'absolute_tolerance', AOCS.Sim.AbsTol, 'controller', 'PD', ...
    'friction_enabled', logical([AOCS.ReactionWheelsConfig.Wheels.friction_enabled]), ...
    'visualization_sample_time_s', sampleTime_s);
assert(all(isfinite(rotation),'all') && all(isfinite(attitudeError)));
writeAocsJson(outputFile, data);
end

function values = sampledSignal(out, name, width, t, method)
signal = out.logsout.get(name).Values;
values = interp1(double(signal.Time(:)), ...
    double(loggedSignalMatrix(signal.Data,width,name)), t, method);
assert(all(isfinite(values),'all'), 'Visualization signal has missing samples.');
end
