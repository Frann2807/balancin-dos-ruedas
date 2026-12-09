% REVISION_CONTROL  Respaldo numerico de 05_control.tex (revision 28/11/2026):
% controlabilidad, observabilidad con el sesgo del giroscopo como estado,
% |s|Ts del polo mas rapido y respuesta lineal discreta desde 5 grados.
% Uso: desde simulacion/, addpath(pwd); run('scripts/revision_control.m')
clear config_N; variables_silencio = true; variables;
A=A_c; B=B_c; fprintf('rank ctrb %d cond %.3g\n', rank(ctrb(A,B)), cond(ctrb(A,B)));
Cenc=[1/r_w 0 -1 0]; Cg=[0 0 0 1];
% aumentado con sesgo del giroscopo (estado constante)
Aa=blkdiag(A,0); Ce=[Cenc 0]; Cga=[Cg 1];
fprintf('bias: enc %d, enc+gyro %d, gyro %d (de 5)\n', rank(obsv(Aa,Ce)), rank(obsv(Aa,[Ce;Cga])), rank(obsv(Aa,Cga)));
Acl=A_d-B_d*K_lqr; p=log(eig(Acl))/Ts; disp(p.');
x=[0;0;5*pi/180;0]; N=1200; th=zeros(1,N); xx=th; v=th;
for k=1:N, th(k)=x(3); xx(k)=x(1); v(k)=-K_lqr*x; x=Acl*x; end
t=(0:N-1)*Ts; ts_th=t(find(abs(th)>0.02*abs(th(1)),1,'last')+1); ts_x=t(find(abs(xx)>0.002,1,'last')+1);
fprintf('ts theta 2%% = %.2f s ; ts x (2 mm) = %.2f s ; max|x| = %.1f mm ; v0 = %.2f V\n', ts_th, ts_x, 1e3*max(abs(xx)), v(1));
fprintf('wTs max = %.2f\n', max(abs(p))*Ts);
