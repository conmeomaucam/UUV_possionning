function [xdot,U,M] = remus100(x,ui,Vc,betaVc,w_c)
%% REMUS100 - MÔ HÌNH ĐỘNG LỰC HỌC 6 BẬC TỰ DO CỦA TÀU NGẦM TỰ HÀNH REMUS 100
% Tác giả gốc: GS. Thor I. Fossen (NTNU, Na Uy)
% Chú thích tiếng Việt chi tiết cho dự án định vị liên hợp ES-EKF 19 trạng thái.
%
% THÔNG SỐ VẬT LÝ CỦA TÀU REMUS 100:
%   - Chiều dài thân tàu (Length): L = 1.6 m
%   - Đường kính thân hình trụ (Diameter): D = 0.19 m (19 cm)
%   - Khối lượng khô (Dry Mass): m = 31.9 kg
%   - Tốc độ tối đa: 2.5 m/s (~5 knots) đạt được khi chân vịt quay 1525 RPM (không có dòng chảy).
%   - Tốc độ hành trình tiêu chuẩn (Cruise speed): 1.5 m/s (~3 knots).
%
% ĐẦU VÀO CỦA HÀM:
%   1. x: Vector trạng thái của UUV, có thể biểu diễn theo 2 cách:
%      - Dạng góc Euler (12x1):
%        x = [ u v w p q r x y z phi theta psi ]'
%      - Dạng Quaternion đơn vị (13x1):
%        x = [ u v w p q r x y z eta eps1 eps2 eps3 ]'
%
%      Ý nghĩa các biến trạng thái:
%        u:      Vận tốc tịnh tiến dọc thân (Surge velocity, m/s) - hướng mũi tàu
%        v:      Vận tốc dạt ngang thân (Sway velocity, m/s) - hướng mạn phải
%        w:      Vận tốc chìm nổi thẳng đứng (Heave velocity, m/s) - hướng đáy tàu
%        p:      Vận tốc góc lắc ngang thân (Roll rate, rad/s) - quay quanh trục dọc x
%        q:      Vận tốc góc chúi/ngóc đầu (Pitch rate, rad/s) - quay quanh trục ngang y
%        r:      Vận tốc góc quay trở hướng bơi (Yaw rate, rad/s) - quay quanh trục đứng z
%        x:      Tọa độ vị trí hướng Bắc trong hệ NED (North position, m)
%        y:      Tọa độ vị trí hướng Đông trong hệ NED (East position, m)
%        z:      Tọa độ độ sâu chìm dưới mặt nước trong hệ NED (Downwards position, m)
%        phi:    Góc nghiêng lắc thân Roll (rad)
%        theta:  Góc chúi/ngóc Pitch (rad)
%        psi:    Góc hướng bơi la bàn Yaw (rad)
%        [eta, eps1, eps2, eps3]: Quaternion biểu diễn hướng (khi dùng vector 13 chiều)
%
%   2. ui: Vector tín hiệu điều khiển cơ cấu chấp hành (3x1):
%      ui = [ delta_r; delta_s; n_p ]
%        delta_r: Góc bẻ bánh lái đuôi lái hướng (Rudder angle, rad) -> điều khiển Yaw
%        delta_s: Góc bẻ cánh lặn đuôi (Stern plane angle, rad) -> điều khiển Pitch và độ sâu
%        n_p:     Tốc độ quay chân vịt (Propeller speed, RPM) -> điều khiển lực đẩy tiến
%
%   3. Vc, betaVc, w_c (Tùy chọn): Tham số dòng chảy đại dương
%        Vc:     Tốc độ dòng chảy ngang (m/s)
%        betaVc: Góc hướng dòng chảy tới trong mặt phẳng ngang (rad)
%        w_c:    Tốc độ dòng chảy thẳng đứng chìm/nổi (m/s)
%
% ĐẦU RA CỦA HÀM:
%   xdot: Vector đạo hàm theo thời gian của x (dx/dt) -> dùng cho tích phân số học (RK4/Euler)
%   U:    Tốc độ tổng hợp của UUV so với mặt đất (Speed, m/s)
%   M:    Ma trận quán tính tổng hợp 6x6 (M = Khối lượng thân tàu MRB + Khối lượng nước kèm MA)

%% =========================================================================
% 1. KIỂM TRA ĐỐI SỐ ĐẦU VÀO VÀ THIẾT LẬP MẶC ĐỊNH
% =========================================================================
if nargin == 0  % Lời gọi rỗng: [~,~,M] = remus100() để lấy ma trận M
    x = zeros(12,1); ui = zeros(3,1); Vc = 0; betaVc = 0; w_c = 0;
end

if (nargin == 2), Vc = 0; betaVc = 0; w_c = 0; end % Mặc định không có dòng chảy
if (nargin == 4), w_c = 0; end                    % Mặc định không có dòng chảy đứng

if (length(ui) ~= 3)
    error('Vector điều khiển ui phải có đúng 3 phần tử: [delta_r; delta_s; n_p]!'); 
end
if (length(x) ~= 12 && length(x) ~= 13)
    error('Vector trạng thái x phải có 12 chiều (Euler) hoặc 13 chiều (Quaternion)!'); 
end

% Hằng số môi trường trọng trường và mật độ nước biển
mu = deg2rad(63.446827); % Vĩ độ chuẩn
g_mu = gravity(mu);      % Gia tốc trọng trường g (m/s^2)
constant = mssConstants();
rho = constant.rho_water; % Mật độ nước (kg/m^3, ~1025 kg/m^3 cho nước biển hoặc ~1000 cho nước ngọt)

%% =========================================================================
% 2. TRÍCH XUẤT VẬN TỐC VÀ GIỚI HẠN BÃO HÒA CƠ CẤU CHẤP HÀNH
% =========================================================================
nu = x(1:6); % Vector vận tốc 6 bậc tự do khung thân: [u; v; w; p; q; r]

if length(x) == 12 % Biểu diễn góc Euler
    psi = x(12);
else % Chuyển đổi Quaternion đơn vị sang góc Yaw (psi)
    psi = atan2(2*(x(10)*x(13) + x(11)*x(12)), 1 - 2*(x(12)^2 + x(13)^2));
end

% Giới hạn cơ khí vật lý của cơ cấu chấp hành:
% - Bánh lái đuôi và cánh lặn bẻ tối đa +-20 độ (+-0.349 rad)
% - Chân vịt quay tối đa 2800 vòng/phút (RPM, cho phép đạt tốc độ calib Boresight 5.0 m/s)
delta_max = deg2rad(20); 
n_max = 2800;            

delta_r = sat(ui(1), delta_max);    % Bánh lái hướng sau bão hòa (rad)
delta_s = sat(ui(2), delta_max);    % Cánh lặn ngóc sau bão hòa (rad)
n_p = sat(ui(3), n_max) / 60;       % Tốc độ chân vịt sau bão hòa đổi sang vòng/giây (RPS)

%% =========================================================================
% 3. MÔ HÌNH HÓA VẬN TỐC DÒNG CHẢY VÀ VẬN TỐC TƯƠNG ĐỐI
% =========================================================================
% Chiếu vận tốc dòng chảy đại dương vào hệ trục tọa độ thân tàu (Body frame):
u_c = Vc * cos( betaVc - psi );                               
v_c = Vc * sin( betaVc - psi );   

nu_c = [u_c; v_c; w_c; 0; 0; 0];              % Vector dòng chảy 6 chiều trong khung thân
Dnu_c = [nu(6)*v_c; -nu(6)*u_c; 0; 0; 0; 0];  % Đạo hàm thời gian của dòng chảy do tàu quay Yaw

% Vận tốc tương đối giữa thân tàu và khối nước bao quanh:
% CHÚ Ý: Toàn bộ lực nâng (lift) và lực cản (drag) sinh ra là do vận tốc tương đối nu_r này!
nu_r = nu - nu_c;                                 
alpha = atan2( nu_r(3), nu_r(1) );                % Góc tấn thủy động (Angle of attack, rad)
U_r = sqrt( nu_r(1)^2 + nu_r(2)^2 + nu_r(3)^2 );  % Tốc độ tương đối với nước (m/s)
U  = sqrt( nu(1)^2 + nu(2)^2 + nu(3)^2 );         % Tốc độ thực tế so với đáy (m/s)

%% =========================================================================
% 4. THÔNG SỐ HÌNH HỌC VÀ KHỐI TÂM / TÂM NỔI CỦA REMUS 100
% =========================================================================
L_auv = 1.6;             % Chiều dài tàu: 1.6 m
D_auv = 0.19;            % Đường kính thân: 0.19 m
S = 0.7 * L_auv * D_auv; % Diện tích cản chiếu bằng = 70% hình chữ nhật bao quanh
a = 1.0096 * L_auv/2;    % Bán trục lớn của hình phỏng cầu tương đương (m = 31.9 kg)
b = 1.0096 * D_auv/2;    % Bán trục nhỏ của hình phỏng cầu tương đương               
r44 = 0.3;               % Hệ số quán tính nước kèm lắc ngang Roll: A44 = r44 * Ix

% Tọa độ Trọng tâm (CG) và Tâm nổi (CB) so với gốc tọa độ thân (CO):
% CHÚ Ý RẤT QUAN TRỌNG: CG nằm thấp hơn CB 2 cm (r_bG(3) = 0.02 m).
% Thiết kế này tạo ra mô-men tự phục hồi thăng bằng (kháng lật) tự nhiên cho tàu!
r_bG = [ 0; 0; 0.02 ];   % Trọng tâm CG (nằm thấp hơn 2 cm)
r_bB = [ 0; 0; 0 ];      % Tâm nổi CB (trùng gốc tọa độ CO)

% Hệ số lực cản ký sinh khi góc tấn alpha = 0 (Parasitic drag coefficient)
Cd = 0.42;                              % Trích từ thực nghiệm của Allen et al. (2000)
CD_0 = Cd * pi * b^2 / S;

%% =========================================================================
% 5. MÔ HÌNH LỰC ĐẨY VÀ MÔ-MEN XOẮN CHÂN VỊT (WAGENINGEN B-SERIES)
% =========================================================================
D_prop = 0.14;     % Đường kính chân vịt: 0.14 m (5.5 inch)
t_prop = 0.1;      % Hệ số giảm lực đẩy do ảnh hưởng dòng chảy đuôi vỏ tàu
Va = 0.944 * U_r;  % Vận tốc dòng nước đi vào đĩa chân vịt (Advance speed)
Ja_max = 0.6632;   % Hệ số tiến tối đa (Advance number)
        
% Các hệ số lực đẩy KT và mô-men cản KQ của chân vịt 3 cánh:
KT_0 = 0.4566; KQ_0 = 0.0700;
KT_max = 0.1798; KQ_max = 0.0312;
        
% Tính toán lực đẩy dọc trục X_prop và mô-men xoắn gây nghiêng Roll K_prop:
if n_p > 0   % Chân vịt quay tới (tạo lực đẩy tiến)
    X_prop = rho * D_prop^4 * ( ... 
        KT_0 * abs(n_p) * n_p + (KT_max-KT_0)/Ja_max * (Va/D_prop) * abs(n_p) );        
    K_prop = rho * D_prop^5 * ( ...
        KQ_0 * abs(n_p) * n_p + (KQ_max-KQ_0)/Ja_max * (Va/D_prop) * abs(n_p) );                 
else         % Chân vịt quay lùi (phanh hãm)
    X_prop = rho * D_prop^4 * KT_0 * abs(n_p) * n_p; 
    K_prop = rho * D_prop^5 * KQ_0 * abs(n_p) * n_p;            
end            

%% =========================================================================
% 6. THÔNG SỐ CÁNH LÁI ĐUÔI VÀ CÁNH LẶN
% =========================================================================
S_fin = 0.00665;         % Diện tích một cánh lái (m^2)

% Bánh lái đuôi lái hướng (Tail rudder - kiểm soát Yaw)
CL_delta_r = 0.5;        % Hệ số lực nâng của bánh lái hướng
A_r = 2 * S_fin;         % Tổng diện tích 2 lá bánh lái trên/dưới (m^2)
x_r = -a;                % Vị trí bánh lái cách trọng tâm về phía đuôi tàu (m)

% Cánh lặn đuôi (Stern plane - kiểm soát Pitch và lặn)
CL_delta_s = 0.7;        % Hệ số lực nâng của cánh lặn
A_s = 2 * S_fin;         % Tổng diện tích 2 cánh lặn ngang hai bên (m^2)
x_s = -a;                % Vị trí cánh lặn cách trọng tâm về phía đuôi tàu (m)

% Thời hằng suy giảm vận tốc cản tuyến tính ở tốc độ thấp:
T1 = 20;                 % Thời hằng cản tiến Surge (giây)
T2 = 20;                 % Thời hằng cản dạt ngang Sway (giây)
zeta4 = 0.3;             % Hệ số tắt dần dao động lắc Roll
zeta5 = 0.8;             % Hệ số tắt dần dao động ngóc Pitch
T6 = 1;                  % Thời hằng cản quay Yaw (giây)

%% =========================================================================
% 7. MA TRẬN KHỐI LƯỢNG MRB VÀ KHỐI LƯỢNG NƯỚC KÈM MA (ADDED MASS)
% =========================================================================
[MRB,CRB] = spheroid(a,b,nu(4:6),r_bG); % Khối lượng và Coriolis của vật rắn thân tàu
[MA,CA] = imlay61(a, b, nu_r, r44);    % Khối lượng và Coriolis thủy động do nước bị kéo theo

% Triệt tiêu các thành phần ghép Munk không ổn định theo giả định mô hình rút gọn:
CA(5,3) = 0; CA(3,5) = 0;  % Ghép Heave - Pitch
CA(5,1) = 0; CA(1,5) = 0;  % Ghép Surge - Pitch
CA(6,1) = 0; CA(1,6) = 0;  % Ghép Yaw
CA(6,2) = 0; CA(2,6) = 0;

% Tổng hợp ma trận khối lượng 6x6 và ma trận Coriolis 6x6:
M = MRB + MA;
C = CRB + CA;

m = MRB(1,1);       % Khối lượng tàu: 31.9 kg
W = m * g_mu;       % Trọng lượng tàu trong không khí (N)
B = W;              % Lực nổi Archimedes (B = W -> Tàu cân bằng nổi lơ lửng trung tính)

%% =========================================================================
% 8. TÍNH TOÁN LỰC CẢN VÀ LỰC PHỤC HỒI THĂNG BẰNG
% =========================================================================
% Ma trận cản thủy động học tiêu tán năng lượng (Damping matrix):
D = Dmtrx([T1 T2 T6],[zeta4 zeta5],MRB,MA,[W r_bG' r_bB']);
D(1,1) = D(1,1) * exp(-3 * U_r); % Giảm cản tuyến tính khi chạy tốc độ cao

% Lực nâng/cản do thân tàu khi có góc tấn alpha (Lift and Drag):
tau_liftdrag = forceLiftDrag(D_auv,S,CD_0,alpha,U_r);

% Lực cản do dòng nước chảy tạt ngang thân hình trụ (Cross-flow drag):
tau_crossflow = crossFlowDrag(L_auv,D_auv,D_auv,nu_r,'cylinder');

% Ma trận chuyển đổi động học tư thế J và ma trận quay R:
if (length(x) == 13)
    [J,R] = quatern(x(10:13));
else
    [J,R] = eulerang(x(10),x(11),x(12));
end

% Lực và mô-men phục hồi thăng bằng (Restoring forces/moments):
% Do trọng tâm CG nằm dưới tâm nổi CB, khi tàu bị nghiêng Roll hoặc Pitch,
% hàm này sẽ sinh ra lực kéo tàu đứng thẳng trở lại.
g = gRvect(W,B,R,r_bG,r_bB);

%% =========================================================================
% 9. TÍNH TOÁN LỰC BẺ LÁI VÀ VECTOR LỰC ĐIỀU KHIỂN TỔNG QUÁT TAU
% =========================================================================
U_rh = sqrt( nu_r(1)^2 + nu_r(2)^2 );  % Vận tốc tương đối trong mặt phẳng ngang
U_rv = sqrt( nu_r(1)^2 + nu_r(3)^2 );  % Vận tốc tương đối trong mặt phẳng đứng

% Lực cản sinh ra do bẻ cánh lái (gây hãm tốc độ tiến):
X_r = -0.5 * rho * U_rh^2 * A_r * CL_delta_r * delta_r^2; 
X_s = -0.5 * rho * U_rv^2 * A_s * CL_delta_s * delta_s^2;

% Lực nâng ngang do bẻ bánh lái hướng delta_r (sinh ra lực đẩy sang ngang Y_r):
Y_r = -0.5 * rho * U_rh^2 * A_r * CL_delta_r * delta_r;

% Lực nâng đứng do bẻ cánh lặn delta_s (sinh ra lực đẩy chìm/nổi Z_s):
Z_s = -0.5 * rho * U_rv^2 * A_s * CL_delta_s * delta_s;

% Đóng gói vector lực và mô-men điều khiển tổng quát tau (6x1):
%   tau(1): Tổng lực đẩy dọc trục x (Lực đẩy chân vịt - Lực cản cánh lái)
%   tau(2): Lực dạt ngang trục y do bẻ bánh lái hướng
%   tau(3): Lực chìm nổi trục z do bẻ cánh lặn
%   tau(4): Mô-men xoắn Roll do phản lực quay chân vịt (chia 10 theo thực nghiệm)
%   tau(5): Mô-men ngóc Pitch: M = -x_s * Z_s (Cánh lặn đuôi bẻ sẽ ấn/nâng đuôi tàu)
%   tau(6): Mô-men quay hướng Yaw: N = x_r * Y_r (Bánh lái đuôi bẻ sẽ bẻ mũi tàu)
tau = zeros(6,1);                                
tau(1) = (1-t_prop) * X_prop + X_r + X_s;
tau(2) = Y_r;
tau(3) = Z_s;
tau(4) = K_prop / 10; 
tau(5) = -x_s * Z_s;  
tau(6) = x_r * Y_r;

%% =========================================================================
% 10. PHƯƠNG TRÌNH VI PHÂN KHÔNG GIAN TRẠNG THÁI (FOSSEN 6-DOF EQUATIONS)
% =========================================================================
% Định luật 2 Newton mở rộng cho tàu ngầm trong chất lưu (Fossen 6-DOF):
%   M * nu_dot + C(nu_r)*nu_r + D(nu_r)*nu_r + g(eta) = tau_tong
%
% Biến đổi tìm gia tốc vận tốc thân tàu nu_dot:
%   nu_dot = Dnu_c + M \ (tau + tau_liftdrag + tau_crossflow - C*nu_r - D*nu_r - g)
%
% Đạo hàm vị trí và tư thế theo hệ quy chiếu dẫn đường NED:
%   eta_dot = J * nu
%
% Đóng gói vector đạo hàm xdot để thuật toán tích phân số học (RK4/ODE) giải:
xdot = [ Dnu_c + M \ ...
            (tau + tau_liftdrag + tau_crossflow - C * nu_r - D * nu_r - g)
         J * nu ];

end
