1.RLC_mpc_controller.m是RLC-mpc例子的主函数
2.mpc_alg.m是按增量形式表达的mpc算法函数
3.RLC_MPC_Plant.m是利用MPC工具箱实现RLC-mpc的主函数，mpc_RLC_dis.slx是被调用的simulink模型
******
4.analytical.m是按非增量形式实现的ACC-mpc例子，VarName1.mat是参考车速的数据
5.mpc_acc.m是利用MPC工具箱实现ACC的主函数，acc.slx是被调用的simulink模型