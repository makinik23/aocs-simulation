function products = record_nadir_pointing_video(dataFile, outputFile, options)
% Description:
%   Records a MATLAB 3D figure as an MPEG-4 movie using exported physical
%   attitude samples. Body vertices are mapped into the true orbital frame D.
%   +z_D points to Earth; the camera follows D rather than inertial space.
%
% Arguments:
%   dataFile - JSON produced by exportNadirVisualizationData.
%   outputFile - Destination MP4 file.
%   options.FrameRate - Video frames per second, default 25.
%   options.PlaybackSpeed - Simulated seconds per video second, default 20.
%   options.TimeWindow_s - Simulation interval to record, default full data.
%   options.Presentation - Clean slide layout, default false.
%   options.OutputSize_px - [width height], or [0 0] for native capture size.
%   options.HoldStart_s / HoldEnd_s - Extra video time on endpoint frames.
%
% Outputs:
%   products - Video, first/last frame, figure and recording metadata paths.

arguments
    dataFile (1,1) string
    outputFile (1,1) string
    options.FrameRate (1,1) double {mustBeFinite,mustBePositive} = 25
    options.PlaybackSpeed (1,1) double {mustBeFinite,mustBePositive} = 20
    options.TimeWindow_s (1,2) double = [0 Inf]
    options.Presentation (1,1) logical = false
    options.OutputSize_px (1,2) double {mustBeInteger,mustBeNonnegative} = [0 0]
    options.HoldStart_s (1,1) double {mustBeFinite,mustBeNonnegative} = 0
    options.HoldEnd_s (1,1) double {mustBeFinite,mustBeNonnegative} = 0
end

data = jsondecode(fileread(dataFile));
assert(strcmp(data.schema,'nadir-3d/v1'),'Unsupported visualization schema.');
sourceTime = data.time_s(:);
assert(numel(sourceTime)>1 && all(diff(sourceTime)>0));
assert(isequal(size(data.rotation_DB),[numel(sourceTime) 9]));
assert(all(isfinite(data.rotation_DB),'all'));
dimensions = data.body_dimensions_m(:).';
validateattributes(dimensions,{'double'},{'numel',3,'finite','positive'});
startTime = max(sourceTime(1),options.TimeWindow_s(1));
stopTime = min(sourceTime(end),options.TimeWindow_s(2));
assert(isfinite(startTime) && isfinite(stopTime) && stopTime>startTime);
assert(all(options.OutputSize_px==0) || all(options.OutputSize_px>0), ...
    'Specify both output dimensions, or [0 0].');
frameTime = (startTime:options.PlaybackSpeed/options.FrameRate:stopTime).';
if frameTime(end)<stopTime-1e-9
    frameTime(end+1) = stopTime;
end
sourceQ = zeros(numel(sourceTime),4);
for k=1:numel(sourceTime)
    R_DB = reshape(data.rotation_DB(k,:),3,3).';
    assert(norm(R_DB.'*R_DB-eye(3),'fro')<1e-9 && det(R_DB)>0);
    sourceQ(k,:) = dcm2quat(R_DB);
    if k>1 && dot(sourceQ(k-1,:),sourceQ(k,:))<0
        sourceQ(k,:) = -sourceQ(k,:);
    end
end

[directory,name,extension] = fileparts(outputFile);
assert(strcmpi(extension,'.mp4'),'Recording output must have .mp4 extension.');
if strlength(directory)>0 && ~isfolder(directory)
    mkdir(directory);
end
products = struct('VideoFile',outputFile, ...
    'FirstFrameFile',fullfile(directory,name+'_start.png'), ...
    'LastFrameFile',fullfile(directory,name+'_end.png'), ...
    'FigureFile',fullfile(directory,name+'.fig'), ...
    'MetadataFile',fullfile(directory,name+'_recording.json'));

fig = figure('Name','Nadir pointing - CubeSat 3U','NumberTitle','off', ...
    'Color','w','WindowStyle','normal','MenuBar','none','ToolBar','none', ...
    'Position',[70 110 1280 720],'Resize','off');
ax = axes(fig,'Position',[0.07 0.15 0.86 0.68], ...
    'Color','w','XColor',[.25 .25 .25],'YColor',[.25 .25 .25], ...
    'ZColor',[.25 .25 .25],'FontSize',12,'GridAlpha',.12);
hold(ax,'on');axis(ax,'equal');axis(ax,'vis3d');
xlim(ax,[-.32 .32]);ylim(ax,[-.32 .32]);zlim(ax,[-.32 .32]);
grid(ax,'on');box(ax,'on');
xlabel(ax,'x_D [m]');ylabel(ax,'y_D [m]');zlabel(ax,'z_D [m]');
view(ax,[-38 22]);camup(ax,[0 0 -1]);camproj(ax,'orthographic');
camzoom(ax,.78);
axis(ax,'off');
ax.SortMethod = 'childorder';
ax.Toolbar = [];
if options.Presentation
    ax.Position=[.05 .18 .90 .68];
    camzoom(ax,.88/.78);
end

signs = [-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1; ...
         -1 -1 1;1 -1 1;1 1 1;-1 1 1];
vertices_B = signs.*(dimensions/2);
faces = [1 4 3 2;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
body = patch(ax,'Vertices',vertices_B,'Faces',faces, ...
    'FaceColor',[.61 .66 .72],'EdgeColor',[.15 .19 .24], ...
    'FaceAlpha',1,'LineWidth',1.4,'FaceLighting','gouraud');
light(ax,'Position',[1 -2 -3],'Style','infinite');
material(ax,'dull');
colors = [.82 .12 .13;.08 .56 .24;.08 .30 .85];
bodyAxes = gobjects(3,1);bodyLabels = gobjects(3,1);
axisNames = {'x','y','z'};
for j=1:3
    referenceLength=.28;labelLength=.303;
    if options.Presentation,referenceLength=.27;labelLength=.29;end
    reference = zeros(3,1);reference(j)=referenceLength;
    quiver3(ax,0,0,0,reference(1),reference(2),reference(3),0, ...
        'Color',colors(j,:),'LineStyle','--','LineWidth',1.5,'MaxHeadSize',.18);
    reference(j)=labelLength;
    label = [axisNames{j} '_D'];
    if j==3,label='z_D  NADIR';end
    text(ax,reference(1),reference(2),reference(3),label, ...
        'Color',colors(j,:),'FontSize',14,'FontWeight','bold');
    bodyAxes(j)=quiver3(ax,0,0,0,0,0,0,0,'Color',colors(j,:), ...
        'LineWidth',3,'MaxHeadSize',.25);
    bodyLabels(j)=text(ax,0,0,0,[axisNames{j} '_B'], ...
        'Color',colors(j,:),'FontSize',14,'FontWeight','bold');
end
if options.Presentation
    annotation(fig,'textbox',[.04 .91 .92 .07],'String','Ustawianie satelity na nadir', ...
        'EdgeColor','none','HorizontalAlignment','center','FontName','Arial', ...
        'FontSize',26,'FontWeight','bold','Color',[.12 .12 .12],'Interpreter','none');
    header=annotation(fig,'textbox',[.04 .835 .92 .06],'String','', ...
        'EdgeColor','none','HorizontalAlignment','center','FontName','Arial', ...
        'FontSize',17,'Color',[.25 .25 .25],'Interpreter','none');
    annotation(fig,'textbox',[.04 .022 .92 .075], ...
        'String',sprintf(['CubeSat 3U  ·  %.0f × %.0f × %.0f cm  ·  odtwarzanie %.0f×\n' ...
        'B — satelita (linie ciągłe)     D — układ orbitalny (linie przerywane)'], ...
        100*dimensions,options.PlaybackSpeed), ...
        'EdgeColor','none','HorizontalAlignment','center','FontName','Arial', ...
        'FontSize',13,'Color',[.3 .3 .3],'Interpreter','none');
else
    header = annotation(fig,'textbox',[.04 .91 .92 .075], ...
        'String','','EdgeColor','none','HorizontalAlignment','center', ...
        'FontSize',17,'Color',[.12 .12 .12],'Interpreter','none');
    annotation(fig,'textbox',[.04 .015 .92 .075], ...
        'String',sprintf(['CubeSat %.0f x %.0f x %.0f cm  |  osie B: ciągłe; D: przerywane\n' ...
        'z_D: nadir  |  odtwarzanie %.0fx  |  fizyczne wyniki modelu PD + RW'], ...
        100*dimensions,options.PlaybackSpeed), ...
        'EdgeColor','none','HorizontalAlignment','center','FontSize',12, ...
        'Color',[.2 .2 .2],'Interpreter','none');
end

writer = VideoWriter(outputFile,'MPEG-4');
writer.FrameRate = options.FrameRate;writer.Quality = 95;
open(writer);
index = 1;
try
    for k=1:numel(frameTime)
        time = frameTime(k);
        while index<numel(sourceTime)-1 && sourceTime(index+1)<time
            index=index+1;
        end
        fraction=(time-sourceTime(index))/(sourceTime(index+1)-sourceTime(index));
        q = interpolateQuaternion(sourceQ(index,:),sourceQ(index+1,:),fraction);
        R_DB = quat2dcm(q);
        body.Vertices = vertices_B*R_DB.';
        for j=1:3
            vector = .22*R_DB(:,j);
            set(bodyAxes(j),'UData',vector(1),'VData',vector(2),'WData',vector(3));
            bodyLabels(j).Position = 1.10*vector.';
        end
        error_deg=acosd(min(1,max(-1,(trace(R_DB)-1)/2)));
        tilt_deg=acosd(min(1,max(-1,R_DB(3,3))));
        if options.Presentation
            header.String=sprintf('Czas symulacji: %.0f s   |   Odchylenie od nadiru: %.1f°', ...
                time,tilt_deg);
        else
            header.String=sprintf('NADIR POINTING  |  t = %6.1f s / %.0f s\nBłąd orientacji: %.2f deg   |   z_B - nadir: %.2f deg', ...
                time,stopTime,error_deg,tilt_deg);
        end
        drawnow limitrate;
        frame = getframe(fig);
        if all(options.OutputSize_px>0)
            frame.cdata=imresize(frame.cdata,fliplr(options.OutputSize_px));
        end
        writeVideo(writer,frame);
        if k==1
            imwrite(frame.cdata,products.FirstFrameFile);
            for holdFrame=1:round(options.HoldStart_s*options.FrameRate)
                writeVideo(writer,frame);
            end
        elseif k==numel(frameTime)
            imwrite(frame.cdata,products.LastFrameFile);
            for holdFrame=1:round(options.HoldEnd_s*options.FrameRate)
                writeVideo(writer,frame);
            end
        end
        if mod(k,100)==0
            fprintf('MATLAB_VIDEO_FRAME %d/%d t=%.1fs\n',k,numel(frameTime),time);
        end
    end
catch problem
    close(writer);
    rethrow(problem);
end
close(writer);
savefig(fig,products.FigureFile);
metadata = struct('SourceDataFile',dataFile,'SourceRun',data.metadata.source_run, ...
    'Software','MATLAB VideoWriter MPEG-4','FrameRate',options.FrameRate, ...
    'PlaybackSpeed',options.PlaybackSpeed, ...
    'FrameCount',numel(frameTime)+round(options.HoldStart_s*options.FrameRate)+round(options.HoldEnd_s*options.FrameRate), ...
    'TrajectoryFrameCount',numel(frameTime),'HoldStart_s',options.HoldStart_s, ...
    'HoldEnd_s',options.HoldEnd_s,'Presentation',options.Presentation, ...
    'SimulationTimeWindow_s',[startTime stopTime], ...
    'VideoDuration_s',(numel(frameTime)+round(options.HoldStart_s*options.FrameRate)+round(options.HoldEnd_s*options.FrameRate))/options.FrameRate, ...
    'Dimensions_m',dimensions,'FrameConvention','v_D = R_DB * v_B', ...
    'FinalAttitudeError_deg',error_deg,'FinalNadirTilt_deg',tilt_deg, ...
    'FrameSize_px',[size(frame.cdata,2) size(frame.cdata,1)]);
writeAocsJson(products.MetadataFile,metadata);
fprintf('MATLAB_VIDEO_COMPLETE %s\n',outputFile);
end

function q = interpolateQuaternion(a,b,fraction)
cosine = dot(a,b);
if cosine<0
    b=-b;cosine=-cosine;
end
if cosine>.9995
    q=(1-fraction)*a+fraction*b;
else
    angle=acos(min(1,cosine));
    q=(sin((1-fraction)*angle)*a+sin(fraction*angle)*b)/sin(angle);
end
q=q/norm(q);
end
