%% BUILD_C2000_CODEGEN.M (Tại thư mục gốc)
% Gọi trực tiếp script sinh mã nguồn C99 và C-MEX tại C2000_ESEKF19/build_c2000_codegen.m
root_dir = fileparts(mfilename('fullpath'));
if isempty(root_dir), root_dir = pwd; end
addpath(fullfile(root_dir, 'C2000_ESEKF19'));
run(fullfile(root_dir, 'C2000_ESEKF19', 'build_c2000_codegen.m'));

