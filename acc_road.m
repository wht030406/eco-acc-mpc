function [lead, gradeActual] = acc_road(s,scenario)
switch scenario
    case 1
        position_m = [0 1200];
        speed_mps = [18 18];
    case {2, 3}
        position_m = [0 270 342 555 666 1200];
        speed_mps = [18 18 10 10 18 18];
    case 4
        position_m = [0 180 255 375 465 525 615 735 870 1200];
        speed_mps = [18 18 12 12 16 16 11 11 18 18];
    otherwise
        error('ACC:scenario','Expected scenario 1 to 4.');
end
s = min(max(s, position_m(1)), position_m(end));
lead = interp1(position_m, speed_mps, s, 'linear');
gradeActual = zeros(size(s));
if scenario == 3
    gradeActual(s >= 300 & s < 600) = 0.5;
end
end
