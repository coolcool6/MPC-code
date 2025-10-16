clc
clear
%% %时间域下解析解
p=50;
m=40;
N=1000;
Ts=0.05;
load VarName1
VP=VarName1;
G=2450;
ini=10;
A=1;
Bu=Ts;
Bd=1;
Cc=1;
wv=1;
wu=1;
Sx=cell(p,1);
for k=1:p
    Sx{k,1}=Cc*A^k;
end
Su=cell(p,m);
for i=1:m
    for j=1:m
        if i>j
            Su{i,j}=Cc*A^(i-j)*Bu;
        elseif i==j
            Su{i,j}=Cc*Bu;
        else
            Su{i,j}=ones(1,1)*0;
        end
    end
end
for i=m+1:p
    for j=1:m
        Su{i,j}=Cc*A^(i-j)*Bu;
    end
end

Sd=cell(p,p);
for i=1:p
    for j=1:p
        if i>=j
            Sd{i,j}=Cc*A^(i-j)*Bd;
        else
            Sd{i,j}=ones(1,1)*0;
        end
    end
end

gammay=cell(p,p);
for i=1:p
    for j=1:p
        if i==j
            gammay{i,j}=(wv*Ts)^0.5;
        else
            gammay{i,j}=0;
        end
    end
end
gammau=cell(m,m);
for i=1:m
    for j=1:m
        if i==j
            gammau{i,j}=(wu*Ts)^0.5;
        else
            gammau{i,j}=0;
        end
    end
end
Sx=cell2mat(Sx);%转换成数值元素
Su=cell2mat(Su);%转换成数值元素
Sd=cell2mat(Sd);%转换成数值元素
gammay=cell2mat(gammay);
gammau=cell2mat(gammau);
D=cell(p,1);
for k=1:p
    d=0;
    D{k}=d;
end
D=cell2mat(D);

for K=1:N%总时域为50秒
    for i=1:p+1
        vr(i)=VP(G+i+K-1);%期望速度序列
    end
    Refer=ones(p,1);%输入参考序列，此例子为期望速度序列
    for i=1:p
        Refer(i)=vr(i);
    end
    Kmpc=inv(Su'*gammay'*gammay*Su+gammau'*gammau)*Su'*gammay'*gammay;
    Ep=Refer-Sx*ini-Sd*D;%误差序列
    U=Kmpc*Ep;%m步的控制序列
    UU(K)=U(1);%总时域的控制序列取每m步预测序列的初值
    ini=ini+Ts*U(1);%滚动的初值
    if K==1
        Epp=Ep;
        UUU=U;
    end
end
%%
v=ones(K+1,1);
v(1) = 10;%速度
for i=1:K
    v(i+1)=v(i)+Ts*UU(i);
end
for i=1:K
    vr(i)=VP(G+i);
end

figure
subplot(211)
stairs(Ts:Ts:(length(v)*Ts),v,'LineWidth',2)
hold on
stairs(Ts:Ts:(length(vr)*Ts),vr,'r--','LineWidth',2)
axis([0 N*Ts 2 inf]);
title('output and setpoint')
ylabel('Velocity, V')
legend('V','Ref','location','southeast')

subplot(212)
stairs(Ts:Ts:(length(UU)*Ts),UU,'LineWidth',2)
legend('U','location','southeast')
axis([0 N*Ts -3 inf]);
title('input')
ylabel('Acceleration, a')
xlabel('time, s')
set(gcf,'color','w')

