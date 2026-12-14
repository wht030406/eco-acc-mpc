function build_eco_acc
m='eco_acc_loop'; p=acc_parameters;
if bdIsLoaded(m), close_system(m,0); end
new_system(m); ws=get_param(m,'ModelWorkspace');
assignin(ws,'scenario',2); assignin(ws,'weight',p.energyWeights(2));
assignin(ws,'state0',[p.mass*p.vLimit^2/2000;p.gap0;0]);
% Independent variable is distance: the model clock advances once per 3 m.
% Elapsed physical seconds are integrated inside the vehicle and logged.
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',num2str(p.ds),...
    'StopTime',num2str(p.length),'ReturnWorkspaceOutputs','on');
put('Sources/Digital Clock','Distance (m)',[20 35 95 65],'SampleTime',num2str(p.ds));
put('Sources/Constant','Scenario and weight',[20 144 115 175],'Value','[scenario;weight]');
put('Signal Routing/Mux','Feedback and preview index',[155 45 160 167],'Inputs','3');
fn('Eco ACC MPC','acc_mpc(u)',1,[220 62 360 105]);
put('Signal Routing/Mux','Plant inputs',[405 93 410 161],'Inputs','2');
fn('EV and battery meter','acc_vehicle(u)',7,[460 106 615 152]);
put('Signal Routing/Demux','State and meters',[660 106 665 180],'Outputs','[3 4]');
put('Discrete/Unit Delay','Measured state',[460 228 605 264],'Orientation','left',...
    'SampleTime',num2str(p.ds),'InitialCondition','state0');
put('Signal Routing/Mux','Trace',[722 85 727 175],'Inputs','3');
put('Sinks/To Workspace','Log',[780 110 875 142],'VariableName','trace','SaveFormat','Timeseries');
wire('Distance (m)/1','Feedback and preview index/1');
wire('Measured state/1','Feedback and preview index/2');
wire('Scenario and weight/1','Feedback and preview index/3');
wire('Feedback and preview index/1','Eco ACC MPC/1');
wire('Feedback and preview index/1','Plant inputs/1'); wire('Eco ACC MPC/1','Plant inputs/2');
wire('Plant inputs/1','EV and battery meter/1'); wire('EV and battery meter/1','State and meters/1');
wire('State and meters/1','Measured state/1'); wire('Measured state/1','Trace/1');
wire('Eco ACC MPC/1','Trace/2'); wire('State and meters/2','Trace/3'); wire('Trace/1','Log/1');
save_system(m);
    function put(lib,name,pos,varargin)
        add_block(['simulink/' lib],[m '/' name],'Position',pos,varargin{:});
    end
    function fn(name,expr,width,pos)
        put('User-Defined Functions/Interpreted MATLAB Function',name,pos,...
            'MATLABFcn',expr,'OutputDimensions',num2str(width));
    end
    function wire(src,dst)
        add_line(m,src,dst,'autorouting','on');
    end
end
