function ok = compile_c2000_mex(varargin)
%COMPILE_C2000_MEX Tu dong bien dich set_timer_resolution.mexw64 va c2000_serial.mexw64.
%   1. Thu goi lenh mex chuan cua MATLAB.
%   2. Neu may chua cai Visual Studio / MinGW, tu dong dung trinh bien dich
%      lcc64.exe + lcclnk64.exe co san trong thu muc cai dat MATLAB (sys/lcc64/lcc64/bin).

    this_dir = fileparts(mfilename('fullpath'));
    targets  = {'set_timer_resolution', 'c2000_serial'};
    ok       = true;

    for k = 1:numel(targets)
        name     = targets{k};
        c_file   = fullfile(this_dir, [name '.c']);
        mex_file = fullfile(this_dir, [name '.' mexext]);

        if ~exist(c_file, 'file')
            ok = false;
            continue;
        end
        if exist(mex_file, 'file') == 3 || exist(mex_file, 'file') == 2
            dc = dir(c_file);
            dm = dir(mex_file);
            if ~isempty(dc) && ~isempty(dm) && dm(1).datenum >= dc(1).datenum
                continue;
            end
            try feval(name, 0); catch, end
            try feval(name, 'close'); catch, end
            clear(name);
            try delete(mex_file); catch, continue; end
        end

        % Buoc 1: Thu mex chuan
        built = false;
        try
            evalc('mex(''-silent'', ''-outdir'', this_dir, c_file);');
            built = (exist(mex_file, 'file') ~= 0);
        catch
            built = false;
        end

        % Buoc 2: Dung lcc64 đi kem MATLAB neu mex chua cau hinh compiler ngoai
        if ~built && ispc
            lcc_dir  = fullfile(matlabroot, 'sys', 'lcc64', 'lcc64');
            lcc_exe  = fullfile(lcc_dir, 'bin', 'lcc64.exe');
            lnk_exe  = fullfile(lcc_dir, 'bin', 'lcclnk64.exe');
            stub_c   = fullfile(lcc_dir, 'mex', 'lccstub.c');
            inc_mex  = fullfile(matlabroot, 'extern', 'include');
            inc_lcc  = fullfile(lcc_dir, 'include64');
            lib_lcc  = fullfile(lcc_dir, 'lib64');
            lib_mw   = fullfile(matlabroot, 'extern', 'lib', 'win64', 'microsoft');

            if exist(lcc_exe, 'file') && exist(lnk_exe, 'file')
                stub_obj = fullfile(this_dir, [name '_stub.obj']);
                main_obj = fullfile(this_dir, [name '.obj']);
                def_file = fullfile(this_dir, [name '.def']);

                fid = fopen(def_file, 'w');
                if fid > 0
                    fprintf(fid, 'LIBRARY %s.%s\nEXPORTS\nmexFunction\n', name, mexext);
                    fclose(fid);
                end

                cmd_c1 = sprintf('"%s" -nodeclspec -Zp8 -dll -c -I"%s" -I"%s" -DMATLAB_MEX_FILE -D__LCC64__ -noregistrylookup -DNDEBUG "%s" -Fo"%s"', ...
                    lcc_exe, inc_mex, inc_lcc, stub_c, stub_obj);
                cmd_c2 = sprintf('"%s" -nodeclspec -Zp8 -dll -c -I"%s" -I"%s" -DMATLAB_MEX_FILE -D__LCC64__ -noregistrylookup -DNDEBUG "%s" -Fo"%s"', ...
                    lcc_exe, inc_mex, inc_lcc, c_file, main_obj);
                cmd_ld = sprintf('"%s" -dll -L"%s" -L"%s" -entry LibMain "%s" "%s" -o "%s" libmx.lib libmex.lib libmat.lib "%s" -s', ...
                    lnk_exe, lib_lcc, lib_mw, stub_obj, main_obj, mex_file, def_file);

                [s1, ~] = system(cmd_c1);
                [s2, ~] = system(cmd_c2);
                if s1 == 0 && s2 == 0
                    [s3, ~] = system(cmd_ld);
                    built = (s3 == 0) && (exist(mex_file, 'file') ~= 0);
                end

                if exist(stub_obj, 'file'), delete(stub_obj); end
                if exist(main_obj, 'file'), delete(main_obj); end
                if exist(def_file, 'file'), delete(def_file); end
                exp_file = fullfile(this_dir, [name '.exp']);
                lib_file = fullfile(this_dir, [name '.lib']);
                if exist(exp_file, 'file'), delete(exp_file); end
                if exist(lib_file, 'file'), delete(lib_file); end
            end
        end

        if ~built
            ok = false;
        end
    end
end

