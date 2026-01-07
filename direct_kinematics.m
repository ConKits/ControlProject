% Computes the configuration all the links of a serial chain mechanism relative to the base frame Psi_0
% Input: unit_twists - cell array of n 6x1 matrices - unit twists of the joints T_i^{(i-1), (i-1)}
%        H0s - cell array of n 4x4 matrices - reference (q = 0) configurations of the links H_i^{i-1}(0)
%        q - nx1 matrix - joint variables q^i
% Output: Hs - cell array of n+1 4x4 matrices - current configurations of the links 0 to n of the serial chain mechanism relative to the base frame Psi_0

function Hs = direct_kinematics(unit_twists, H0s, q)
    n = length(unit_twists);
    Hs = cell(1, n+2);
    Hs{1} = eye(4); % base frame
    
    function W_hat = twist_hat(xi)
        % xi assumed to be [omega; v] (3+3)
        w = xi(1:3);   % angular
        v = xi(4:6);   % linear
        W_hat = [skew(w), v;
                  0 0 0, 0];
    end

    function S = skew(w)
        S = [  0    -w(3)  w(2);
              w(3)   0    -w(1);
             -w(2)  w(1)    0   ];
    end

    for i = 1:n
        xi = unit_twists{i};
        % exponential of the twist * q(i)
        exp_twist = expm(twist_hat(xi) * q(i));

        % cumulative transform (left-multiply current transform)
        Hs{i+1} = Hs{i} * exp_twist * H0s{i};
        %disp(Hs{i});
       
    end
    Hs{end}=Hs{end-1}*H0s{end}; % Frame of the E.E.
end