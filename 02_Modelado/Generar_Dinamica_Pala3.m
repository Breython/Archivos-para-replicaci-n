function Generar_Dinamica_Pala3()
% Euler-Lagrange para la planta vacia basada en Xacro.
P=Parametros_Pala3();
base=fileparts(mfilename('fullpath')); destino=fullfile(base,'generadas');
if ~exist(destino,'dir'), mkdir(destino); end
syms r1 r2 d1 vr1 vr2 vd1 ar1 ar2 ad1 real
q=[r1;r2;d1]; dq=[vr1;vr2;vd1]; ddq=[ar1;ar2;ad1];
T=Cinematica_Pala3(q,P);
ez=sym([0;0;1]); ey=T{1}(1:3,1:3)*sym([0;1;0]);
Jwc=[ez,sym(zeros(3,2))]; Jwm=[ez,ey,sym(zeros(3,1))];
K=sym(0); U=sym(0);
fprintf('\nConstruyendo energias...\n');
for i=1:4
    Ti=T{i}; Ri=Ti(1:3,1:3);
    ph=Ti*[sym(P.pc(:,i),'r');1]; pc=ph(1:3);
    vc=jacobian(pc,q)*dq;
    if i==1, Jw=Jwc; else, Jw=Jwm; end
    w=Jw*dq; I0=Ri*sym(P.I(:,:,i),'r')*Ri.';
    mi=sym(P.m(i),'r');
    K=K+(mi*(vc.'*vc)+w.'*I0*w)/2;
    U=U+mi*sym(P.g,'r')*pc(3);
end
K=simplify(K); U=simplify(U);
M=simplify(hessian(K,dq)); G=simplify(jacobian(U,q).');
C=sym(zeros(3));
for k=1:3
    for j=1:3
        for i=1:3
            C(k,j)=C(k,j)+(diff(M(k,j),q(i))+diff(M(k,i),q(j))-diff(M(i,j),q(k)))*dq(i)/2;
        end
    end
end
C=simplify(C);
L=K-U; momento=jacobian(L,dq).';
Tau=simplify(jacobian(momento,q)*dq+jacobian(momento,dq)*ddq-jacobian(L,q).');
Md=sym(zeros(3));
for i=1:3, Md=Md+diff(M,q(i))*dq(i); end
S=Md-2*C;
residuos={simplify(Tau-M*ddq-C*dq-G),simplify(M-M.'), ...
          simplify(K-dq.'*M*dq/2),simplify(S+S.'), ...
          simplify(subs(C,dq,zeros(3,1)))};
nombres={'Euler-Lagrange','Simetria M','Energia cinetica','Estructura Mdot-2C','C en reposo'};
for i=1:numel(residuos)
    ok=isAlways(residuos{i}==0,'Unknown','false');
    if ~all(ok(:))
        disp(residuos{i}); error('No se pudo verificar: %s. Revisar antes de usar.',nombres{i});
    end
    fprintf('OK: %s\n',nombres{i});
end
fprintf('Generando funciones...\n');
matlabFunction(M,'File',fullfile(destino,'Matriz_M3'),'Vars',{q});
matlabFunction(C,'File',fullfile(destino,'Matriz_C3'),'Vars',{q,dq});
matlabFunction(G,'File',fullfile(destino,'Vector_G3'),'Vars',{q});
matlabFunction(K,U,'File',fullfile(destino,'Energia_Pala3'),'Vars',{q,dq});
D=P.D; save(fullfile(destino,'Modelo_Pala3.mat'),'P','q','dq','ddq','M','C','G','D','K','U','T','residuos');
addpath(destino); clear Matriz_M3 Matriz_C3 Vector_G3 Energia_Pala3
pruebas=[-.0030292314319693148,.16679567966892517,-1.0283167195132328; ...
         -.0029608659369522172,.1465575373513941,-2.506178491961961; ...
          .3064415095678861,.2930270613177619,-2.467614509724363].';
for k=1:3
    Mk=Matriz_M3(pruebas(:,k)); [~,flag]=chol((Mk+Mk.')/2);
    assert(flag==0,'M no es positiva definida en prueba %d',k);
    fprintf('OK: positividad numerica de M en prueba %d\n',k);
end
fprintf('\nFunciones generadas en: %s\n',destino);
fprintf('Uso: M=Matriz_M3(q); C=Matriz_C3(q,dq); G=Vector_G3(q);\n');
fprintf('D viscosa separada. No incluye carga util, rotores, friccion seca ni fuerzas de cable.\n');
fprintf('Estas funciones 3D no sustituyen directamente las funciones 4D de Integral.slx.\n');
end
