function h=stage2_sha256(file)
fid=fopen(file,'rb');assert(fid>=0);c=onCleanup(@()fclose(fid));data=fread(fid,inf,'*uint8');md=java.security.MessageDigest.getInstance('SHA-256');md.update(data);h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2)',1,[]));
end
