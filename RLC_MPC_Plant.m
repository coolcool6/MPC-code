clc
clear
close all
Ac=[-3,-0.2;100,0];
Bcu=[0.2;0];
Bcd=[0;0];
Cc=[0,1];
D=0;
plant=ss(Ac,Bcu,Cc,D);
plant.OutputName={'U'};
x0(1,1)=0;
x0(2,1)=0;
%%
%MPC控制器参数设定
Ts=0.05;
p=50;
m=40;
MPC1=mpc(plant,Ts,p,m);
MPC1.MV=struct('Min',-inf,'Max',inf,'RateMin',-inf,'RateMax',inf);
MPC1.Weight=struct('ManipulatedVariablesRate',40,'OutputVariables',1.5,'ManipulatedVariables',0);
%%
%求出
ss1=c2d(ss(Ac,Bcu,Cc,D),Ts);
A=ss1.A;
Bu=ss1.B;
Cc=ss1.C;
ss2=c2d(ss(Ac,Bcd,Cc,D),Ts);
Bd=ss2.B;
%%
N=1500;
T=zeros(N,2);
T(1:N,1)=[0:Ts:Ts*(N-1)];
T(10:N,2)=1;
T(351:N,2)=3;
T(600:N,2)=5;
T(1100:N,2)=3;
[t,m,n1,n2,n3]=sim('mpc_RLC_dis',(N-1)*Ts,[]);%m对应的是输出电流、输出电压、输入电压（均作为状态在改变）
subplot(211)
plot(t,n2,t,n3,'r--','linewidth',2)
title('output and setpoint')
ylabel('Output voltage, V')
legend('U','Ref','location','southeast')
subplot(212)
stairs(t,n1,'linewidth',2)
legend('U','location','southeast')
title('input')
ylabel('Input voltage, V')
xlabel('time, s')