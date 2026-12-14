function output=acc_vehicle(input)
% Distance-domain state update and battery meter, evaluated per 3 m cell.
persistent p
if isempty(p), p=acc_parameters; end
s=input(1); E=input(2); gap=input(3); elapsed=input(4);
scenario=input(5); wheel=input(7);
[lead,grade]=acc_road(s,scenario);
speed=sqrt(2000*E/p.mass);
resistance=p.drag*speed^2+p.mass*p.gravity*(p.roll*cosd(grade)+sind(grade));
motor=min(p.driveMax,max(wheel,p.regenMin));
friction=min(0,max(p.frictionMin,wheel-motor));
accel=(motor+friction-resistance)/p.mass;
dt=p.ds/speed;
nextE=E+p.mass*accel*p.ds/1000;
assert(nextE>0 && abs(wheel-motor-friction)<1e-3,'Unachievable plant command');
batteryWh=polyval(p.batteryFit,motor)*p.ds/3600;
output=[nextE;gap+dt-p.ds/lead;elapsed+dt;motor;friction;batteryWh;accel];
end
