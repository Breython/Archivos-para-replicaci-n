function T = Cinematica_Pala3(q,P)
% T{i}: pose respecto a base_link, orden cabina/soporte/mango/balde.
% Funciona con q numerico o simbolico.
if nargin<2, P=Parametros_Pala3(); end
q=q(:); assert(numel(q)==3,'q debe ser [r1;r2;d1].');
r1=q(1); r2=q(2); d1=q(3);
if isa(q,'sym')
    T=cell(1,4);
    a=sym(P.a,'r'); pc=sym(P.p_cabina,'r');
    pp=sym(P.p_pivote,'r'); pm=sym(P.p_mango,'r'); pb=sym(P.p_balde,'r');
else
    T=cell(1,4); a=P.a; pc=P.p_cabina;
    pp=P.p_pivote; pm=P.p_mango; pb=P.p_balde;
end
Rz=[cos(r1),-sin(r1),0;sin(r1),cos(r1),0;0,0,1];
Ry=[cos(r2),0,sin(r2);0,1,0;-sin(r2),0,cos(r2)];
T{1}=[Rz,pc;0,0,0,1];
T{2}=T{1}*[Ry,pp;0,0,0,1];
T{3}=T{2}*[eye(3),pm+d1*a;0,0,0,1];
T{4}=T{3}*[eye(3),pb;0,0,0,1];
end
