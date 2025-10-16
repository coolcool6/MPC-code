function delta_u=mpc_alg(A,Bu,Bd,Cc,delta_x,delta_d,k,yc,r,p,m,Q,R)
%A,B,C,D分别为状态空间方程系数
%delta_x为当前时刻输出变化量,delta_d为可测干扰变化量
%k为当前时间对应的离散时间序数,yc为当前输出参数,r为参考序列,p为预测时域,m为控制时域,Q为跟踪权重,R为输入变化权重
%计算矩阵化后的四个传递参数Sx,I,Sd,Su
nc=size(Cc,1);
nu=size(Bu,2);
%%
%赋值Sx,Sd,Su,I,Ik,同时更新参考输出R(k+1)
Sx=cell(p,1);
Su=cell(p,m);
Sd=cell(p,1);
%S1,S2,S3分别为Sx,Sd,Su末行待加矩阵
S1=cell(1,1);
S2=cell(1,1);
S3=cell(1,m);
I=cell(p,1);
Ik=cell(1,m);
for i=1:p
   S1{1,1}=Cc*A^(i);
   S2{1,1}=Cc*A^(i-1)*Bd;
   if i==1
       Sx{i,1}=S1{1,1};
       Sd{i,1}=S2{1,1};
   else
       Sx{i,1}=Sx{i-1,1}+S1{1,1};
       Sd{i,1}=Sd{i-1,1}+S2{1,1};
   end   
   for j=1:m
       [row3,column3]=size(Cc*Bu);
       if i>=j
           S3{1,j}=Cc*A^(i-j)*Bu;
       else
           S3{1,j}=zeros(row3,column3);
       end
       if i==1
           Su{i,j}=S3{1,j};
       else
           Su{i,j}=Su{i-1,j}+S3{1,j};
       end  
   end
   %在k（当前时刻）的基础上记录p预测时域内的参考输出
   Refer(i,1)=r(k+i,1);
   %赋值I
   I{i,1}=eye(nc);
end
%计算[Inu*nu 0 ... 0]
for i=1:m
    if i==1
        Ik{1,i}=eye(nu);
    else
        Ik{1,i}=zeros(nu);
    end
end
%转换成数值元素
Sx=cell2mat(Sx);
Su=cell2mat(Su);
Sd=cell2mat(Sd);
I=cell2mat(I);
Ik=cell2mat(Ik);
%计算Kmpc
Kmpc=Ik*inv(Su'*(Q'*Q)*Su+R'*R)*(Su'*(Q'*Q));
%%
%计算Ep
Ep=Refer-Sx*delta_x-I*yc-Sd*delta_d;
%计算Δu
delta_u=Kmpc*Ep;
end