%% Week 6 | Kp and Ki comparison for vehicle-cruise-control
% Run the whole script with the project open. The model files are not edited.
% Set the next line to false to run only the three Week 6-3 cases.
includeKi = true;
[KpResults, KiResults] = compareGains(includeKi);

function [pTable,iTable] = compareGains(includeKi)
    modelNames = ["week6_1_performance_logging"; "week6_2_p_gain_test"; ...
        "week6_3_p1000_test"; "week6_5_i60_test"; "week6_4_i70_test"];
    gains = [500 25 500; 800 25 500; 1000 25 500; 1000 60 500; 1000 70 500];
    n = 3 + 2*includeKi;
    thisDir = fileparts(mfilename('fullpath'));
    roots = {thisDir, fileparts(thisDir), pwd, fileparts(pwd)};
    project = matlab.project.rootProject;
    if ~isempty(project)
        roots = [{char(project.RootFolder)}, roots];
    end
    root = '';
    for j = 1:numel(roots)
        if isfile(fullfile(roots{j},'vehicle-cruise-control.prj')) && ...
                isfolder(fullfile(roots{j},'simulink'))
            root = roots{j};
            break
        end
    end
    if isempty(root)
        root = uigetdir(pwd,'Select vehicle-cruise-control (contains simulink)');
        assert(~isequal(root,0),'No project selected.');
    end
    files = fullfile(root,'simulink',modelNames(1:n) + ".slx");
    for k = 1:n
        assert(isfile(files(k)), 'Missing model: %s', files(k));
    end
    fprintf('Project folder: %s\n',root);
    oldConfig = Simulink.fileGenControl('getConfig');
    restoreConfig = onCleanup(@() Simulink.fileGenControl('setConfig', ...
        'config',oldConfig));
    cache = fullfile(root,'slprj');
    Simulink.fileGenControl('set','CacheFolder',cache,'CodeGenFolder',cache, ...
        'createDir',true,'keepPreviousPath',false);
    metrics = zeros(n,8);
    runs = cell(n,2);
    for k = 1:n
        name = char(modelNames(k));
        fprintf('[%d/%d] %s\n',k,n,name);
        if ~bdIsLoaded(name)
            load_system(char(files(k)));
        end
        assert(strcmpi(get_param(name,'FileName'),char(files(k))), ...
            'A different copy of %s is open. Check its folder.',name);
        assert(strcmp(get_param(name,'Dirty'),'off'), ...
            '%s has unsaved edits. Check them before comparing.',name);
        vars = struct('m',1500,'rho',1.225,'Cd',0.30,'A_front',2.2, ...
            'Cr',0.015,'g',9.81,'v0',20,'Kp',gains(k,1),'Ki',gains(k,2),'Kd',500);
        params = {'P','I','D'};
        for j = 1:3
            s = strtrim(get_param([name '/PID controller'],params{j}));
            if isfield(vars,s)
                actual = vars.(s);
            else
                actual = str2double(s);
            end
            assert(actual == gains(k,j),'Check %s gain in %s.',params{j},name);
        end
        in = Simulink.SimulationInput(name);
        fields = fieldnames(vars);
        for j = 1:numel(fields)
            in = in.setVariable(fields{j},vars.(fields{j}));
        end
        in = in.setModelParameter('StopTime','150','ReturnWorkspaceOutputs','on');
        out = sim(in);
        data = out.get('simData');
        t = data.Time(:);
        x = data.Data;
        assert(size(x,2)==6 && size(x,1)==numel(t) && all(isfinite(x(:))) ...
            && abs(t(1))<1e-8 && abs(t(end)-150)<1e-8 && all(diff(t)>=0), ...
            'Unexpected simData for %s.',name);
        v = x(:,2);
        e = x(:,3);
        assert(max(abs(x(:,1)-30))<1e-6 && max(abs(e-(x(:,1)-v)))<1e-6, ...
            'Check the speed reference and error signal in %s.',name);
        d = t>=30;
        td = t(d);
        metrics(k,:) = [sqrt(trapz(t,e.^2)/(t(end)-t(1))), ...
            sqrt(trapz(td,e(d).^2)/(td(end)-td(1))), ...
            max(0,max(-e(~d))),min(v(t>=30 & t<60)),max(v(t>=60 & t<90)), ...
            min(v(t>=90)),abs(e(end)),max(x(d,6))];
        runs(k,:) = {t,v};
    end
    results = array2table([gains(1:n,:) metrics],'VariableNames', ...
        {'Kp','Ki','Kd','Overall_RMSE','Disturbance_RMSE','Startup_Overshoot', ...
        'Uphill_Min','Downhill_Max','Return_Min','Final_Abs_Error','Peak_Brake_N'});
    pTable = results(1:3,:);
    iTable = table();
    disp('Week 6-3 | Kp sweep (speed metrics in m/s, brake in N)');
    disp(pTable)
    showRuns(runs,1:3,gains(:,1),'Kp','Ki = 25, Kd = 500');
    if includeKi
        iTable = results(3:5,:);
        disp('Week 6-4 | Ki sweep (speed metrics in m/s, brake in N)');
        disp(iTable)
        showRuns(runs,3:5,gains(:,2),'Ki','Kp = 1000, Kd = 500');
    end
end

function showRuns(runs,idx,gains,label,fixed)
    fig = figure('Name',['Week 6 | ' label ' comparison']);
    layout = tiledlayout(fig,2,1,'TileSpacing','compact');
    colors = [0.84 0.36 0.12; 0.19 0.48 0.89; 0.04 0.66 0.49];
    for tile = 1:2
        ax = nexttile(layout);
        hold(ax,'on');
        for j = 1:numel(idx)
            k = idx(j);
            plot(ax,runs{k,1},runs{k,2},'LineWidth',1.8,'Color',colors(j,:), ...
                'DisplayName',sprintf('%s = %d',label,gains(k)));
        end
        yline(ax,30,'--','DisplayName','Target');
        xline(ax,[30 60 90],':','HandleVisibility','off');
        grid(ax,'on');
        ylabel(ax,'Speed (m/s)');
        if tile == 1
            xlim(ax,[0 150]);
            title(ax,['Full response | ' fixed]);
            legend(ax,'Location','southeast','NumColumns',2);
        else
            xlim(ax,[30 150]);
            ylim(ax,[27.9 34]);
            title(ax,'Grade disturbance and recovery');
            xlabel(ax,'Time (s)');
        end
    end
end
