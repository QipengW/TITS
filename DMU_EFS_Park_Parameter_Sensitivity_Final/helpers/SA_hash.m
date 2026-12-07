function h=SA_hash(file)
md=java.security.MessageDigest.getInstance('SHA-256');f=fopen(file,'rb');assert(f>=0);c=onCleanup(@()fclose(f));md.update(fread(f,inf,'*uint8'));h=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2)',1,[]));
end
