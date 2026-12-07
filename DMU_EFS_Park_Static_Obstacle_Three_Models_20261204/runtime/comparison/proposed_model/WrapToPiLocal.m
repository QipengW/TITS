function a = WrapToPiLocal(a)
%WRAPTOPILOCAL  Wrap angles to [-pi, pi].
a = mod(a + pi, 2*pi) - pi;
end
