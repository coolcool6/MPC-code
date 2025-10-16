clc
clear
%% 
load VarName1
VP=VarName1;
G=2450;
Ac=0;
Bcu=1;
Bcd=0;
Cc=1;
D=0;
plant=ss(Ac,Bcu,Cc,D);
plant.OutputName={'U'};
x0=10;
%%
%MPC控制器参数设定 
Ts=0.05;
p=50;
m=40;
MPC1=mpc(plant,Ts,p,m);
MPC1.MV=struct('Min',-inf,'Max',inf,'RateMin',-inf,'RateMax',inf);
MPC1.Weight=struct('ManipulatedVariablesRate',0,'OutputVariables',1,'ManipulatedVariables',1);%权重系数
%%
%离散化
ss1=c2d(ss(Ac,Bcu,Cc,D),Ts);
A=ss1.A;
Bu=ss1.B;
Cc=ss1.C;
ss2=c2d(ss(Ac,Bcd,Cc,D),Ts);
Bd=ss2.B;
%%
N=1000;
T=zeros(N,2);
T(1:N,1)=[0:Ts:Ts*(N-1)];
for i=1:N
    T(i,2)=VP(G+i-1);
end
[t,m,n1,n2,n3]=sim('acc',(N-1)*Ts,[]);
figure
subplot(211)
plot(t,n2,t,n3,'r--','linewidth',2)
title('output and setpoint')
ylabel('Velocity, V')
axis([0 N*Ts 2 inf]);
legend('V','Ref','location','southeast')

subplot(212)
stairs(t,n1,'linewidth',2)
legend('a','location','southeast')
title('input')
ylabel('Acceleration, a')
axis([0 N*Ts -3 inf]);
xlabel('time, s')
set(gcf,'color','w')