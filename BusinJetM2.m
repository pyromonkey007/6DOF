%   BusinJetM.m
%	FLIGHT Aerodynamic Coefficients of the Business Jet Aircraft, Thrust Model,
%	and Geometric and Inertial Properties
%	Business Jet -- Mach-Dependent, Low Angle of Attack Model

    clear
    global mSim ACtype MODEL Ixx Iyy Izz Ixz S b cBar
    ACtype  =  'BusinJetM';
    MODEL   =   'Mach';
    disp('  ')
    disp(['Assemble Mach-Dependent Model'])
    disp(['ACtype = ',ACtype,' MODEL = ',MODEL])
    disp('  ')
%	Typical Mass and Inertial Properties
	mSim    =	4536;				% Reference Mass, kg
	Ixx		=	35926.5;			% Roll Moment of Inertia, kg-m^2
	Iyy		=	33940.7;			% Pitch Moment of Inertia, kg-m^2
	Izz		=	67085.5;			% Yaw Moment of Inertia, kg-m^2
	Ixz		=	3418.17;			% Nose-high(low) Product of Inertia, kg-m^2
%	Geometric Properties
	cBar    =	2.14;				% Mean Aerodynamic Chord, m
	b		=	10.4;				% Wing Span, m
	S		=	21.5;				% Reference Area, m^2
	taperw	=	0.507;				% Wing Taper Ratio
	ARw		=	5.02;				% Wing Aspect Ratio
	sweepw	=	13 * .01745329;		% Wing 1/4-chord sweep angle, rad
	ARh		=	4;					% Horizontal Tail Aspect Ratio
	sweeph	=	25 * .01745329;		% Horiz Tail 1/4-chord sweep angle, rad
	ARv		=	0.64;				% Vertical Tail Aspect Ratio
	sweepv	=	40 * .01745329;		% Vert Tail 1/4-chord sweep angle, rad
	lvt		=	4.72;				% Vert Tail Length, m
%	Maximum Static Thrust @ Sea Level, newtons
	StaticThrust    =	26243.2;
%	Aerodynamic Data Tables for Business Jet Aircraft
%	Data Tables for Mach-Dependent Business Jet Model
	MachTable	=	[0 0.1 0.2 0.3 0.4 0.5 0.55 0.6 0.65 0.7 0.725 0.75 ...
        0.76 0.77 0.78 0.79 0.8 0.81 0.82 0.83 0.84 0.85 0.86 0.87 0.88 ...
        0.89 0.9]; % deg '
    MachLength =   length(MachTable);
%	Mach Effects
    for i = 1:MachLength
        Mach=   MachTable(i);
	    PrFac(i)			=	1/(sqrt(1 - Mach^2));										% Prandtl Factor
	    WingMach(i)		    =	1/(1 + sqrt(1 + ((ARw/(2*cos(sweepw)))^2) ...
						        *(1 - Mach^2 * cos(sweepw))));									% Modified Helmbold equation
	    HorizTailMach(i)    =	1/(1 + sqrt(1 + ((ARh/(2*cos(sweeph)))^2) ...
						        *(1 - Mach^2 * cos(sweeph))));									% Modified Helmbold equation
	    VertTailMach(i)	    =	1/(1 + sqrt(1 + ((ARv/(2*cos(sweepv)))^2) ...
						        *(1 - Mach^2 * cos(sweepv))));									% Modified Helmbold equation
    end
    WingMach        =   WingMach/WingMach(1);
    HorizTailMach   =   HorizTailMach/HorizTailMach(1);
    VertTailMach    =   VertTailMach/VertTailMach(1);
%   Longitudinal
%	Compressible Lift Coefficients
	CLTable		    =	0.0747*WingMach;	% Zero-AoA Lift Coefficient
	CLAlphaTable    =   5.8279*WingMach;	% Lift Slope, per rad
	CLqHatTable     =	7.4838*WingMach;    % Pitch-Rate Effect, per rad/s
	CLdETable	    =	0.5774*WingMach;    % Elevator Effect, per rad
    CLdFTable       =   0.859*WingMach;     % Wing Flap Effect, per rad
	CLdSTable	    =	2.5*CLdETable;    %
%	Compressible Drag Coefficients
    CDTable         =	0.0254*PrFac;           % Parasite Drag Coefficient
	epsilon 	    =	0.0718;	                % Induced Drag Factor
    CDAlphaTable    =   zeros(1,MachLength);    % Elevator Effect, per rad
    CDqHatTable     =   zeros(1,MachLength);    % Elevator Effect, per rad
    CDdETable       =   zeros(1,MachLength);    % Elevator Effect, per rad
    CDdFTable       =   0.057*PrFac;            % Wing Flap Effect, per rad
    CDdSTable       =   zeros(1,MachLength);    % Stabilator Effect, per rad
%	Compressible Pitch Moment Coefficients
	CmTable	        =	-0.0006*HorizTailMach;	% Zero-AoA Moment Coefficient
	CmAlphaTable    =	-1.0671*HorizTailMach ; % Static Stability, per rad
	CmqHatTable     =   -15.1292*HorizTailMach; % Pitch-Rate + Alpha-Rate Effect, per rad/s
    SMsim           =   -CmAlphaTable(1,1)/CLAlphaTable(1,1);
	CmdETable	=	-1.3749*HorizTailMach;	% Elevator Effect, per rad
    CmdFTable   =   0.114*HorizTailMach;    % Wing Flap Effect, per rad
	CmdSTable   =	2.5*CmdETable;          % HorizTailMachStabilator Effect, per rad
%   Lateral-Directional
%   Compressible Side-Force Coefficients
	CYBetaTable	=	-0.6261*VertTailMach;   % Side-Force Slope (dBeta), per rad
    CYpHatTable =   zeros(1,MachLength);
    CYrHatTable =   zeros(1,MachLength);
	CYdATable	=	-0.00699*WingMach;		% Aileron Effect, per rad
	CYdRTable	=	0.1574*VertTailMach;	% Rudder Effect, per rad
    CYdASTable	=	-0.1*CYdATable;         % Asymmetric Spoiler Effect, per rad
	ClBetaTable	=	-0.1649*WingMach;   % Dihedral Effect (dBeta), per rad
	ClpHatTable =   -0.8124*WingMach;
    ClrHatTable =   -0.0104*WingMach;
    CldATable	=	0.1377*WingMach;    % Aileron Effect, per rad
	CldRTable	=	0.0175*WingMach;	% Rudder Effect, per rad
    CldASTable	=	-0.1*CldATable;     % Asymmetric Spoiler Effect, per rad
    CnBetaTable	=	0.1434*VertTailMach;
    CnpHatTable =   0.0104*WingMach;
    CnrHatTable =   0.0649*VertTailMach;
	CndATable	=	0.0014*WingMach;
	CndRTable	=	-0.0698*VertTailMach;
	CndASTable	=	-0.1*CndATable;
    save('MachModelData','ACtype','MODEL','mSim','SMsim','Ixx','Iyy','Izz','Ixz','cBar','b','S',...
        'StaticThrust','epsilon','MachTable','MachLength',...
        'CLTable','CLAlphaTable','CLqHatTable','CLdETable','CLdFTable','CLdSTable',...
        'CDTable','CDqHatTable','CDdETable','CDdFTable','CDdSTable',...
        'CmTable','CmAlphaTable','CmqHatTable','CmdETable','CmdFTable','CmdSTable',...
        'CYBetaTable','CYpHatTable','CYrHatTable','CYdATable','CYdRTable','CYdASTable',...
        'ClBetaTable','ClpHatTable','ClrHatTable','CldATable','CldRTable','CldASTable',...
        'CnBetaTable','CnpHatTable','CnrHatTable','CndATable','CndRTable','CndASTable');