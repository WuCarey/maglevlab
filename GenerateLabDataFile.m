%% Run this code to generate the mat file (called 'LabData.mat') that you will bring to lab
% Have the precompensator transfer function F and the PID gains (Ki, Kp, and Kd) in your workspace
% The mat file will save in your current working directory. 
% Save this mat % file (LabData.mat) to a memory stick and bring to lab. 
% You can also email this mat file to the GSI before your lab session.

try
    [Fnum, Fden] = tfdata(F,'v'); % returns the precompensators numerator and denominator coefficenints as row vectors
    save("LabData.mat", 'Ki', 'Kp', 'Kd', 'Fnum', 'Fden')
catch ME
    warning("Load failed: %s", ME.message);
    fprintf("Trying to run the script first ...\n");
    MaglevDesign
    fprintf("Script running finished. Run this script again.\n");
end
