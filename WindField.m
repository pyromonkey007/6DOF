function windb = WindField(height, phir, thetar, psir)
%	FLIGHT Wind Field for Validation Suite
%
%   This is a MODIFIED version of the original file. It reads wind
%   conditions from a global variable set by the test harness script.

%   Declare the global variable that holds the current test case's wind
    global CURRENT_WIND

%   Conversion Factors
    kt2ms = 0.5144; % Knots to meters/second
    D2R = pi/180;

%   Get wind speed and direction from the global structure
    wind_speed_ms = CURRENT_WIND.speed_kts * kt2ms;
    wind_dir_rad  = CURRENT_WIND.dir_deg * D2R;

%   Calculate wind components in the Earth frame (North, East, Down)
%   Wind direction is where the wind is COMING FROM. A 90-deg wind (from East)
%   has a negative component on the East (y) axis.
    winde = [-wind_speed_ms * cos(wind_dir_rad); ...
             -wind_speed_ms * sin(wind_dir_rad); ...
             0]; % No vertical wind

%   Rotate wind from Earth-frame to Body-frame using the provided DCM function
    HEB		=	DCM(phir,thetar,psir);
    windb	=	HEB * winde; % Body-axis wind components [u_wind; v_wind; w_wind]
end