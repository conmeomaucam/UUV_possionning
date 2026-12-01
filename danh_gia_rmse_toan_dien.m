function varargout = danh_gia_rmse_toan_dien()
%% DANH_GIA_RMSE_TOAN_DIEN.M
% Hàm đánh giá RMSE toàn diện, gọi trực tiếp so_sanh_co_va_khong_boresight.m
if nargout > 0
    varargout{1} = so_sanh_co_va_khong_boresight();
else
    so_sanh_co_va_khong_boresight();
end
end

