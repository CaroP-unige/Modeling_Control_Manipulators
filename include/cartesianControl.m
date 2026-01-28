%% Kinematic Model Class - GRAAL Lab
classdef cartesianControl < handle
    % KinematicModel contains an object of class GeometricModel
    % gm is a geometric model (see class geometricModel.m)
    properties
        gm % An instance of GeometricModel
        k_a
        k_l
    end

    methods
        % Constructor to initialize the geomModel property
        function self = cartesianControl(gm,angular_gain,linear_gain)
            if nargin > 2
                self.gm = gm;
                self.k_a = angular_gain;
                self.k_l = linear_gain;
            else
                error('Not enough input arguments (cartesianControl)')
            end
        end
        function [x_dot]=getCartesianReference(self,bTg)
            %% getCartesianReference function
            % Inputs :
            % bTg : goal frame
            % Outputs :
            % x_dot : cartesian reference for inverse kinematic control

            bTt = self.gm.getToolTransformWrtBase();
            current_tool_position = bTt(1:3, 4); % current tool position 
            current_tool_orientation = bTt(1:3, 1:3); % current tool orientation

            bOg = bTg(1:3, 4); % goal position
            bRg = bTg(1:3, 1:3); % goal orientation


            b_ni_tb = [self.k_a * eye(3) zeros(3); zeros(3) self.k_l * eye(3)];
            tTg = bTt\bTg;

            R = tTg(1:3,1:3);

            [h,theta] = RotToAngleAxis(R);

            b_rho_tg = bTt(1:3,1:3) * h * theta;

            b_r_tg = bTg(1:3,4) - bTt(1:3,4);

            x_dot = b_ni_tb * [b_rho_tg; b_r_tg];

        end
    end
end



function [h,theta] = RotToAngleAxis(R)
% Given a rotation matrix this function
% should output the equivalent angle-axis representation values,
% respectively 'theta' (angle), 'h' (axis)
% Check that R is a valid rotation matrix using IsRotationMatrix()

% initializations
    I = eye(3, 3);
    h = [0 0 0];
    theta = 0;
    tolerance = 1e-3; 
    
    % Check if matrix R is a valid rotation matrix
    if IsRotationMatrix(R) == true 
        if isequal(R, I) % check if R is equal to the Identity matrix
            theta = 0;
            h = [1 0 0];
            disp('Theta = 0, h can be arbitrary');
            return;
        end

        theta = acos((trace(R) - 1) / 2);

        % special case theta = pi
        if (abs(theta - pi) < tolerance)

            h_absolute = sqrt((diag(R) + 1) / 2); %calculates all the abs of diagonal elements with formula
            i_select = find(h_absolute > 0, 1); %finds the correct i dagger, with positive value

            h(i_select) = h_absolute(i_select); % h(i_dagger)

            for j = setdiff (1:3, i_select) % selects the index of all the elements apart from i_select 
                h(j) = sign_x(h(i_select))  * sign_x(R(i_select,j)) * sqrt((R(j,j) + 1)/2); %calculates the other two h elements
            end
            
        else
         % generic case: theta ∈ [0,pi]
           a = vex((R - R')/2); % a = axial vector
           h = a / sin(theta);
        end
        return;
    else
        error('Matrix inserted is not valid');
    end
end

% if the input is 0 (no sign) the function returns 1 instead of 0
function sgn = sign_x(x)
    if x == 0
        sgn = 1;
    else
        sgn = sign(x);
    end
end

function a = vex(S_a)
% input: skew matrix S_a (3x3)
% output: the original a vector (3x1)
    a = [S_a(3, 2); S_a(1, 3); S_a(2, 1)];
end



function [isRotationMatrix] = IsRotationMatrix(R)
% The function checks that the input R is a valid rotation matrix,
%  that is a valid element of SO(3).
% Return true if R is a valid rotation matrix, false otherwise. In the
% latter case, print a warning pointing out the failed check.

    [r, c] = size(R); % dimentions of R to verify that is squared
    I = eye(r, c);    
    Orth_matrix = R' * R; % to verify if R is Orthogonal
    tolerance = 1e-3; 

    if (r == c && r == 3)     
        if (abs(det(R) - 1) < tolerance  && norm(Orth_matrix - I) < tolerance)
            isRotationMatrix = true;
            disp('R is a valid rotation matrix');
            return;
        else 
           isRotationMatrix = false;
           disp('R is not a rotation matrix');
           return;
        end
    else
        error('failed check, Matrix is not 3x3') % warning case
    end
    
end
