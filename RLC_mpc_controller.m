clc
clear
close all
%%
%系统方程
Ac=[-3,-0.2;100,0];
Bcu=[0.2;0];
Bcd=[0;0];
Cc=[0,1];
D=0;
%离散化
Ts=0.05;
ss1=c2d(ss(Ac,Bcu,Cc,D),Ts);
A=ss1.A;
Bu=ss1.B;
Cc=ss1.C;
ss2=c2d(ss(Ac,Bcd,Cc,D),Ts);
Bd=ss2.B;
%%
%定义控制器参数
p=50;
m=40;
%跟踪权重
Q=1.5*eye(p);
%输入变化权重
R=40*eye(m);
%%
% 定义参考输出，初始化输入序列
N=1500;
Y=zeros(N-p,1);
U=zeros(N-p,1);
% Predefined reference
T=zeros(N,1);
T(10:N,1)=1;
T(351:N,1)=3;
T(600:N,1)=5;
T(1100:N,1)=3;
% T(100:N,2)=2;
% T(451:N,2)=1;
% T(700:N,2)=3;
% T(1200:N,2)=4;
%%
%行表示电流(row=1)或电压(row=2)
%初始化状态变量
x(1,1)=0;
x(2,1)=0;
%赋值u(-1)
u=0;
%赋值x(-1)
record=zeros(2,1);
Y=zeros(N-p,1);
%% Simulation
%这里没有加入扰动
for k=1:N-p
    delta_x=x-record;
    %更新k时刻的x值并记录为record
    record=x;
    delta_d=0;
    Y(k,1)=Cc*x;
    %mpc_alg是mpc求解器，自定义函数
    delta_u=mpc_alg(A,Bu,Bd,Cc,delta_x,delta_d,k,Y(k,1),T,p,m,Q,R);
    u=u+delta_u;
    U(k,1)=u;
    %更新k+1时刻的x
    x=A*x+Bu*u;
end
%%
figure
t=(0:N-p-1)*Ts;
subplot(211)
plot(t,Y,t,T(1:N-p),'r--','linewidth',2)
title('output and setpoint')
ylabel('Output voltage, V')
legend('U','Ref','location','southeast')
subplot(212)
stairs(t,U,'linewidth',2)
legend('U','location','southeast')
title('input')
ylabel('Input voltage, V')
xlabel('time, s')