function summary=run_eco_acc
% Run from eco_acc using MATLAB, Simulink and Optimization Toolbox R2022b.
clear acc_mpc acc_vehicle
p=acc_parameters; model='eco_acc_loop';
load_system(model);
settingsBlock=find_system(model,'SearchDepth',1,'BlockType','Constant');
assert(isscalar(settingsBlock),'Expected one scenario and weight Constant block.');
folder='results'; if ~isfolder(folder), mkdir(folder); end
% Basic physics checks at 18 m/s on the flat, including friction blending.
initial=[0;p.mass*p.vLimit^2/2000;p.gap0;0;1;1];
drive=acc_vehicle([initial;1000]); coast=acc_vehicle([initial;0]);
brake=acc_vehicle([initial;-4500]);
assert(drive(1)>initial(2) && coast(1)<initial(2) && brake(1)<coast(1));
assert(drive(6)>0 && brake(6)<0 && brake(4)==-3500 && brake(5)==-1000);
scenarioNames=["steady","lead_braking","grade_error","two_slowdowns"]; labels=["tracking","eco"];
records=cell(numel(scenarioNames)*2,1);
for scenario=1:numel(scenarioNames)
    for k=1:2
        input=Simulink.SimulationInput(model);
        input=input.setBlockParameter(settingsBlock{1},'Value',...
            mat2str([scenario;p.energyWeights(k)]));
        output=sim(input);
        s=output.trace.Time; raw=output.trace.Data;
        assert(isequal(s,(0:p.ds:p.length)') && all(isfinite(raw),'all'));
        [lead,grade]=acc_road(s,scenario);
        v=sqrt(2000*raw(:,1)/p.mass); gap=raw(:,2); t=raw(:,3);
        % Final row is the arrival state; no further 3 m cell is traversed.
        F=raw(:,4); motor=raw(:,5); friction=raw(:,6); wh=raw(:,7); acc=raw(:,8);
        F(end)=NaN; motor(end)=NaN; friction(end)=NaN; wh(end)=NaN; acc(end)=NaN;
        cellRows=1:numel(s)-1; dt=diff(t);
        jerk=[NaN;diff(acc(cellRows))./dt(1:end-1);NaN];
        tripWh=[0;cumsum(wh(cellRows))]; recovered=-sum(min(0,wh(cellRows)));
        leadTime=-p.gap0+[0;cumsum(p.ds./lead(cellRows))];
        assert(max(abs(t-leadTime-gap))<1e-8 && max(abs(diff(t)-p.ds./v(cellRows)))<1e-8);
        assert(abs(v(end)-p.vLimit)<1e-5 && all(dt>0));
        trace=table(s,t,lead,v,gap,grade,F,max(motor,0),min(motor,0),friction,...
            wh,tripWh,acc,jerk,'VariableNames',{'distance_m','time_s','lead_at_position_mps',...
            'ego_mps','time_gap_s','grade_deg','wheel_N','traction_N','regen_N','friction_N',...
            'interval_net_Wh','cumulative_Wh','accel_mps2','jerk_mps3'});
        writetable(trace,fullfile(folder,scenarioNames(scenario)+"_"+labels(k)+".csv"));
        traces{k}=trace; %#ok<AGROW>
        viol=gap<p.gapMin-1e-5 | gap>p.gapMax+1e-5 | v>p.vLimit+1e-5 | v<p.vMin-1e-5;
        assert(all(abs(F(cellRows)-motor(cellRows)-friction(cellRows))<1e-3));
        assert(~any(viol),'Realized speed or arrival gap outside its bounds');
        assert(min(v)>=min(lead)-0.5,'Excessive speed undershoot');
        jr=sqrt(sum(jerk(2:end-1).^2.*dt(1:end-1))/sum(dt(1:end-1)));
        rec=table(scenarioNames(scenario),labels(k),p.energyWeights(k),s(end),t(end),v(end),...
            min(gap),max(gap),sum(viol),tripWh(end),recovered,...
            -sum(friction(cellRows))*p.ds/3600,jr,min(motor(cellRows)),...
            max(motor(cellRows)),min(friction(cellRows)),...
            'VariableNames',{'scenario','controller','energy_weight','distance_m','trip_s',...
            'final_mps','min_gap_s','max_gap_s','violating_nodes','net_Wh','recovered_Wh',...
            'friction_work_Wh','jerk_rms_mps3','min_motor_N','max_motor_N','min_friction_N'});
        rec.min_ego_mps=min(v); rec.min_lead_mps=min(lead);
        rec.speed_rmse_mps=sqrt(mean((v-lead).^2));
        rec.gap_rmse_s=sqrt(mean((gap-p.gap0).^2));
        rec.peak_decel_mps2=max(0,-min(acc(cellRows)));
        records{2*(scenario-1)+k}=rec;
        fprintf('%s / %s: %.4f Wh, %.3f s, min gap %.3f s\n',...
            scenarioNames(scenario),labels(k),tripWh(end),t(end),min(gap));
    end
    plot_pair(traces,scenarioNames(scenario),folder);
end
summary=vertcat(records{:}); base=summary.net_Wh(1:2:end);
summary.saving_pct=100*(1-summary.net_Wh./repelem(base,2));
writetable(summary,fullfile(folder,'summary.csv')); disp(summary);
end

function plot_pair(rows,name,folder)
f=figure('Visible','off','Position',[100 100 1050 740]); cleanup=onCleanup(@()close(f));
tiledlayout(3,2,'TileSpacing','compact'); a=rows{1}; b=rows{2}; x=a.distance_m;
nexttile; plot(x,a.ego_mps,x,b.ego_mps,x,a.lead_at_position_mps,'k:');
ylabel('Speed (m/s)'); legend('Tracking','Eco','Lead at same position','Location','best'); grid on;
nexttile; plot(x,a.time_gap_s,x,b.time_gap_s); yline(3,'k:'); ylabel('Arrival gap (s)'); grid on;
nexttile; stairs(x,[a.wheel_N b.wheel_N]); ylabel('Wheel force (N)'); grid on;
nexttile; stairs(x,[b.traction_N b.regen_N b.friction_N]); ylabel('Eco force (N)'); legend('Drive','Regen','Friction'); grid on;
nexttile; plot(x,a.cumulative_Wh,x,b.cumulative_Wh); ylabel('Net battery energy (Wh)'); xlabel('Distance (m)'); grid on;
nexttile; plot(x,a.jerk_mps3,x,b.jerk_mps3); ylabel('Jerk (m/s^3)'); xlabel('Distance (m)'); grid on;
sgtitle(strrep(name,'_',' ')); exportgraphics(f,fullfile(folder,name+".png"),'Resolution',150);
end
