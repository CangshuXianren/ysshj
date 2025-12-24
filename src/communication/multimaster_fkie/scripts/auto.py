
#!/usr/bin/python
# -*- coding: UTF-8 -*-
import numpy as np
import random
from matplotlib import pyplot as plt
import time
from scipy.interpolate import make_interp_spline

#x = np.array([6, 7, 8, 9, 10, 11, 12])
#y = np.array([1.53E+03, 5.92E+02, 2.04E+02, 7.24E+01, 2.72E+01, 1.10E+01, 4.70E+00])
#x_smooth = np.linspace(x.min(), x.max(), 300)
#y_smooth = make_interp_spline(x, y)(x_smooth)
#plt.plot(x,y)
#plt.plot(x_smooth, y_smooth)
#plt.show()


#全局数据区

sortSet = []
hybridSet = []
absoluteSet = []
preferenceSet = []
Ds = []
Dh = []
D  = []

def licha(R):
    """
    离差最大化算法
    """
    Ri = np.zeros(shape=(4,6))
    for i in range(4):
        for j in range(6):
            for k in range(4):
                Ri[i][j] = Ri[i][j] + abs(R[k][j] - R[i][j])
    Rmax = np.max(Ri, axis=0) #每列最大值
    base = np.sum(Rmax, axis=0)
    #求解w
    w = np.zeros(6)
    for j in range(6):
        w[j] = (Rmax[j]) / base

    
    #求解效用总值Z
    z = np.matmul(R, w)

    #返回效用值
    return w


def absolute(R):
    """
    最大差算法
    """
    
    Rmax = np.max(R, axis=0) #每列最大值
    Dvalue = np.zeros(shape=(4,4))

    #差值矩阵
    for i in range(4):
        for j in range(4):
            Dvalue[i][j] = abs(R[i][j] - Rmax[j])

    #差值矩阵列求和
    Dsum = np.sum(Dvalue,axis=0)
    Dsum2 = Dsum ** 2
    base = np.sum(Dsum2, axis=0) ** 0.5

    #求解w
    w = np.zeros(4)
    for j in range(4):
        w[j] = (Dsum[j]) / base

    #归一化处理
    wsum = np.sum(w,axis=0)
    for j in range(4):
        w[j] = (w[j]) / wsum
    
    #求解效用总值Z
    z = np.matmul(R, w)
    
    #返回效用值
    return w
    
def preference(R,H):
    """
    偏好算法
    """
    RH = np.zeros(shape=(4,4))
    #转换为偏差大小
    for i in range(4):
        RH[i] = (R[i] - H[i]) ** 2
    
    Rsum = np.sum(RH, axis=0)
    
    base = 0
    for j in range(4):
        base = base + (1 / Rsum[j])

    #求解w
    w = np.zeros(4)

    for j in range(4):
        w[j] = 1 / (Rsum[j] * base)
    #求解效用总值Z
    z = np.matmul(R, w)
    
    #返回效用值
    return w




def random_num(down, up, times):
    """
    随机浮点数序列
    """
    index = np.random.uniform(low=down, high=up, size=(times,))
    return index

def plotPic(vector):
    x = np.array(range(len(vector)))
    y = vector
    x_smooth = np.linspace(x.min(), x.max(), 1000)
    y_smooth = make_interp_spline(x, y)(x_smooth)
    #plt.ylim(0.5, 1) #固定y轴的范围
    plt.plot(x_smooth + 1, y_smooth)
    plt.show()

def random_vector(num, down, up, times):
    """
    生成分段的随机数组
    num---段数
    down---下限列表
    up---上限列表
    times---次数列表
    """
    resVec = []
    for i in range(num):
        resVec.extend((random_num(down[i], up[i], times[i])).tolist())
    return resVec

def random_matrix(param_list):
    """
    生成6*n的态势矩阵S的多个版本
    param_list---每个list都是一个num, down, up, times
    """
    plt.figure(figsize=(16,8), dpi=80)
    resMat = []
    for i in range(len(param_list)):
        resMat.append(random_vector(param_list[i][0], param_list[i][1], param_list[i][2], param_list[i][3]))
        plt.plot(range(len(resMat[i])),resMat[i], label = str(i))
    resMatT = list(map(list, zip(*resMat))) #列表转置
    plt.legend()
    plt.show()
    return resMatT

def get_situation(S):
    """
    获取态势矩阵
    """
    #P = np.array([[1.0, 0],
    #              [0.6, 0.4],
    #              [0.3, 0.7],
    #              [0  , 1.0]]) #自主等级态势分配，固定值

    Hla = np.array([[1, 0,   0,   0.8, 0.6],#等级-行为矩阵 4*5
                    [0, 0.7, 0.4,  0,   0.3],
                    [0, 0.5, 0.8,   0,   0.1],
                    [0, 0,   0,   0,   0]])#检查传感器、修改规划参数、检查规划路径、远程遥控、协助识别定位


                                                    #整体性       环境复杂性     颠簸性     识别稳定性    可达性
    Has = np.array([[1, 0,   0,     0,    0], #检查传感器         
                    [0, 0.6, 0.6,   0,   0.4], #修改规划参数
                    [0, 0.8, 0.6,   0,   0.5], #检查规划路径
                    [0, 0.9, 0.3,   0,   0.4], #远程遥控
                    [0, 0,   0,     0.9, 0.9]])#协助定位
    Hls = np.matmul(Hla, Has)#等级-状态矩阵 4*5
    print('用户矩阵：')
    print(Hls)
    #O = np.matmul(P,Sa)
    S = S[0]
    O = np.zeros(shape=(4, 5))
         #整体性       环境复杂性     颠簸性     识别稳定性    可达性
    P = [[0.0, 0.0, 0.0, 0.0, 0.0],
         [1.0, 0.3, 0.4, 0.4, 0.4],
         [1.0, 0.8, 0.8, 0.6, 1.0],
         [1.0, 1.0, 1.0, 1.0, 1.0]]#信任模型，等级与态势的信任关系
    for i in range(np.size(Hls, 0)):
        value = np.zeros(5)
        for j in range(np.size(Hls, 1)):
            value[j] = Hls[i][j] * (1 - P[i][j]) + P[i][j] * S[j]
            if (value[j] > 1):
                value[j] = 1
        #print(P[i], Ssh)
        #value = np.matmul(P[i], Ssh)#结合模型要改
        O[i] = value
    print('总矩阵：')
    print(O)
    return O

def autonomy_level(matrixS):
    
    timestamp_ns_start = time.time_ns()

    for i in range(np.size(matrixS, 0)): #行数
        #O = get_situation(np.array(matrixS[i]))
        O = get_situation(np.array(matrixS))
        #任务
        T = [[1,0,0,0],
             [0,1,0,0],
             [0,0,1,0],
             [0,0,0,0],
             [0,0,0,1]]
        O = np.matmul(O, T)
        print('after transform:')
        print(O)
        #规范化
        Omax = np.max(O, axis=0) #每列最大值
        Omin = np.min(O, axis=0) #每列最小值
        R = np.zeros(shape=(4,4))
        for i in range(4):
            for j in range(4):
                if (Omax[j] != Omin[j]):
                    R[i][j] = (O[i][j] - Omin[j]) / (Omax[j] - Omin[j])
                else:
                    R[i][j] = 1
                #R[i,j] = (Omax[j] - O[i,j]) / (Omax[j] - Omin[j])
        #A = absolute(O)
        #人的偏好
        H = np.array([0.6, 0.2, 0.2, 0.2]) 
        #TOPSIS权重获取的两种方式
        ws = absolute(R)
        wh = preference(R, H)
        #求解D+ D-
        Rmx = np.max(R,axis = 0)
        Rmn = np.min(R,axis = 0)
        C = np.zeros(4)
        D = np.zeros(4)
        E = np.zeros(4)
        DSP = np.zeros(4)
        DSN = np.zeros(4)
        DHP = np.zeros(4)
        DHN = np.zeros(4)
        DP  = np.zeros(4)
        DN  = np.zeros(4)
        for i in range(4):
            Dsp = 0
            Dhp = 0
            Dsn = 0
            Dhn = 0
            for j in range(4):
                Dsp += (ws[j] * ((Rmx[j] - R[i][j]) **2))
                Dhp += (wh[j] * ((Rmx[j] - R[i][j]) **2))
                Dsn += (ws[j] * ((Rmn[j] - R[i][j]) **2))
                #print('befor', j, ':' ,Dhn)
                Dhn += (wh[j] * ((Rmn[j] - R[i][j]) **2))
                #print('after', j, ':' ,Dhn)
            Dsp = np.sqrt(Dsp)
            Dhp = np.sqrt(Dhp)
            Dsn = np.sqrt(Dsn)
            Dhn = np.sqrt(Dhn)
            DSP[i] = Dsp
            DHP[i] = Dhp
            DSN[i] = Dsn
            DHN[i] = Dhn
            DN[i] = np.sqrt(Dsn**2 + Dhn**2)
            DP[i] = np.sqrt(Dsp**2 + Dhp**2)
            C[i]  = np.sqrt((Dsp**2 + Dhp**2) / (Dsn**2 + Dhn**2))
            D[i]  = Dsp / Dsn
            E[i]  = Dhp / Dhn
            
        
        absoluteSet.append(D) #绝对差最大结果
        preferenceSet.append(E) #偏好结果
        hybridSet.append(C) 
        print(C)
        print(np.argsort(C) + 1) #递增
        print(D)
        print(np.argsort(D) + 1) #递增
        print(E)
        print(np.argsort(E) + 1) #递增
        print(O.T)

        timestamp_ns_stop = time.time_ns()
        print(f"Time used is {(timestamp_ns_stop - timestamp_ns_start)/1000000} ms")

        ##绘图
        plt.figure(figsize=(8,4), dpi=80)
        
        O = O.T
        Level = ['L1', 'L2', 'L3', 'L4']

        #双向柱状图
        plt.subplot(1,3,1)
        #plt.title("基于最大差的理想值")
        plt.barh(Level,DSP,color='red',height=0.2,label='D+')
        plt.barh(Level,-DSN,color='blue',height=0.2,label='D-')
        plt.legend()
        plt.subplot(1,3,2)
        #plt.title("基于用户偏好的理想值")
        plt.barh(Level,DHP,color='red',height=0.2,label='D+')
        plt.barh(Level,-DHN,color='blue',height=0.2,label='D-')
        plt.legend()
        plt.subplot(1,3,3)
        #plt.title("混合指标下的理想值")
        plt.barh(Level,DP,color='red',height=0.2,label='D+')
        plt.barh(Level,-DN,color='blue',height=0.2,label='D-')
        plt.legend()
        #双向柱状图
        # plt.ylim(0, 1.2) #固定y轴的范围
        # plt.plot(Level,O[0],color="blue",linewidth=1,linestyle='--',label='Intergrity', marker='o')
        # plt.plot(Level,O[1],color="red",linewidth=1,linestyle='--',label='Complexity', marker='+')
        # plt.plot(Level,O[2],color="magenta",linewidth=1,linestyle='--',label='Turbulence', marker='*')
        # plt.plot(Level,O[3],color="black",linewidth=1,linestyle='--',label='Reachability', marker='v')


        #plt.plot(Level,np.matmul(matrixS[0],T),color="brown",linewidth=1,linestyle='-',label='orinigal', marker='>')
        plt.legend()
        plt.show()
        ##绘图
        #absoluteSet.append(A) #绝对差最大结果
        #preferenceSet.append(B) #偏好结果
        
        sortSet.append((np.argsort(C) + 1)) #排序结果,大的放前面
        #print(C, np.argsort(-C) + 1)

def plot_result():
    plt.figure(figsize=(16,8), dpi=80)


    absoluteSetT = list(map(list, zip(*absoluteSet)))
    plt.subplot(2,2,1)
    plt.title("absoluteSet")
    for i in range(4):
        plt.plot(np.array(range(len(absoluteSetT[i]))) + 1, absoluteSetT[i], label = 'L' + str(4 - i))
    plt.legend()
    
    preferenceSetT = list(map(list, zip(*preferenceSet)))
    plt.subplot(2,2,2)
    plt.title("preferenceSet")
    for i in range(4):
        plt.plot(np.array(range(len(preferenceSetT[i]))) + 1, preferenceSetT[i], label = 'L' + str(4 - i))
    plt.legend()

    hybridSetT = list(map(list, zip(*hybridSet)))
    plt.subplot(2,2,3)
    plt.title("hybridSet")
    for i in range(4):
       plt.plot(np.array(range(len(hybridSetT[i]))) + 1, hybridSetT[i], label = 'L' + str(4 - i))
    plt.legend()

    sortSetT = [[],[],[],[]]
    for i in range(np.array(sortSet).shape[0]):
        for j in range(4):
            sortSetT[sortSet[i][j] - 1] += [4 - j]


    plt.subplot(2,2,4)
    plt.title("sortSet")
    for i in range(4):
        plt.plot(np.array(range(np.array(sortSet).shape[0])) + 1, sortSetT[i], label = 'L' + str(4 - i))
    plt.legend()

    plt.show()
    
def recognizePlot():
    plt.figure(figsize=(12,6), dpi=160)
    index_ls = ['fail', 'success', 'fail', 'success', 'success']
    quanzizhu = [[1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 0],
                [1, 1, 0, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 1, 0, 0, 0, 1],
                [1, 0, 1, 0, 1, 0, 1, 0, 0, 1, 0, 1, 1, 1, 1, 1, 0, 0, 1, 1]]
    banzizhu = [[1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 0],
                [1, 1, 0, 1, 1, 0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
                [1, 0, 1, 0, 1, 1, 1, 1, 1, 1, 1, 1 ,1, 1, 1, 1 ,0, 0, 1, 1]]
    quanshoudong = [[1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
                    [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
                    [1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1]]
    plt.ylim(-0.2, 3.8)
    plt.yticks([0,1, 2,3, 4], index_ls, fontsize =14)
    plt.xticks([1, 10, 20, 22, 29,31, 41, 43, 48, 52, 57, 62], ['a1', 'a10', 'a20', 'b1', 'P1', 'b10', 'b20', 'c1', 'P2', 'c10', 'P3', 'c20'], fontsize = 14)
    #全自动
    plt.plot(np.array(range(20)) + 1, np.array(quanzizhu[0]),color="red",linewidth=1,linestyle='-',label='Fully autonomous', marker='o')
    plt.plot(np.array(range(20)) + 22,np.array(quanzizhu[1]),color="red",linewidth=1,linestyle='-', marker='s')
    plt.plot(np.array(range(20)) + 43,np.array(quanzizhu[2]),color="red",linewidth=1,linestyle='-', marker='v')
    #半自动
    plt.plot(np.array(range(20)) + 1, np.array(banzizhu[0]) + 2,color="blue",linewidth=1,linestyle='-',label='Variable autonomous', marker='o')
    plt.plot(np.array(range(20)) + 22,np.array(banzizhu[1]) + 2,color="blue",linewidth=1,linestyle='-', marker='s')
    plt.plot(np.array(range(20)) + 43,np.array(banzizhu[2]) + 2,color="blue",linewidth=1,linestyle='-', marker='v')
    #全手动
    plt.plot(np.array(range(20)) + 1, np.array(quanshoudong[0]) + 3,color="black",linewidth=1,linestyle='-',label='Fully manual', marker='o')
    plt.plot(np.array(range(20)) + 22,np.array(quanshoudong[1]) + 3,color="black",linewidth=1,linestyle='-', marker='s')
    plt.plot(np.array(range(20)) + 43,np.array(quanshoudong[2]) + 3,color="black",linewidth=1,linestyle='-', marker='v')

    plt.text(32,  3.2, 'Autonomy level changes', ha='center', va= 'bottom',fontsize=8)
    plt.text(45,  3.2, 'Autonomy level changes', ha='center', va= 'bottom',fontsize=8)
    plt.text(54,  3.2, 'Autonomy level changes', ha='center', va= 'bottom',fontsize=8)
    plt.axvline(x=29, ymin=0.36,ymax=0.7,color='k',linestyle='dashed')
    plt.axvline(x=48, ymin=0.36,ymax=0.7,color='k',linestyle='dashed')
    plt.axvline(x=57, ymin=0.36,ymax=0.7,color='k',linestyle='dashed')
    #plt.rcParams['font.sans-serif'] = ['SimHei']  # 用来正常显示中文标签
    plt.ylabel('Identification result category', fontsize = 16)
    plt.xlabel('Identify scene sequences', fontsize = 16)
    plt.legend()


    plt.show()

def barPlot():
    plt.figure(figsize=(16,9), dpi=150)
    size = 3
    y1 = [94.117, 55.5, 91.667]
    y2 = [94.117, 64.7, 93.75]
    y3 = [50,     35,   45]
    x = np.arange(size) + 1
    total_width, n = 0.7, 3     # 有多少个类型，只需更改n即可
    width = total_width / n
    x = x - (total_width - width) / 2

    plt.bar(x, y1,  width=width, label='Fully autonomous',color='red')
    plt.bar(x + width, y2, width=width, label='Variable autonomous',color='deepskyblue')
    plt.bar(x + 2 * width, y3, width=width, label='Fully manual', color='green')

    
    plt.text(1 - 0.2333, y1[0]+0.05, '%.3f' % y1[0], ha='center', va= 'bottom',fontsize=16)
    plt.text(1, y2[0]+0.05, '%.3f' % y2[0], ha='center', va= 'bottom',fontsize=16) 
    plt.text(1 + 0.2333, y3[0]+0.05, '%.3f' % y3[0], ha='center', va= 'bottom',fontsize=16) 

    plt.text(2 - 0.2333, y1[1]+0.05, '%.3f' % y1[1], ha='center', va= 'bottom',fontsize=16)
    plt.text(2, y2[1]+0.05, '%.3f' % y2[1], ha='center', va= 'bottom',fontsize=16) 
    plt.text(2 + 0.2333, y3[1]+0.05, '%.3f' % y3[1], ha='center', va= 'bottom',fontsize=16) 

    plt.text(3 - 0.2333, y1[2]+0.05, '%.3f' % y1[2], ha='center', va= 'bottom',fontsize=16)
    plt.text(3, y2[2]+0.05, '%.3f' % y2[2], ha='center', va= 'bottom',fontsize=16) 
    plt.text(3 + 0.2333, y3[2]+0.05, '%.3f' % y3[2], ha='center', va= 'bottom',fontsize=16) 

    plt.ylim(0, 100)
    plt.xlim(0.4, 3.8)
    plt.xticks([1, 2, 3],['a Simple scene', 'b Occluded scene', 'c Edge scene'], fontsize = 16)
    plt.legend(loc="upper right")  # 防止label和图像重合显示不出来
    #plt.rcParams['font.sans-serif'] = ['SimHei']  # 用来正常显示中文标签
    plt.ylabel('Unit recognition accuracy(%)', fontsize = 16)
    #plt.xlabel('场景')

    #plt.title("title")
    plt.show()

def navigationPlot():
    plt.figure(figsize=(12,6), dpi=180)
    plt.ylim(0, 1.2)
    plt.xlim(0, 175)
    t = 159

    Intergrity = random_vector(1, [1],[1], [t]) #ok
    Reachability = random_vector(4, [0.98, 0.92, 0.87, 0.82],[0.99, 0.94, 0.91, 0.85], [150,3,3,3])#

    Turbulence = []
    Turbulence.extend(random_vector(3, [0.92, 0.79, 0.92],[0.94, 0.84, 0.94], [57, 7, 159-62]))

    Complexity = [0.931, 0.93, 0.928, 0.925, 0.923, 0.921, 0.902, 0.898, 0.882, 0.863,
                  0.857, 0.844, 0.835, 0.815, 0.803, 0.799, 0.783, 0.773, 0.769, 0.752,
                  0.728, 0.675, 0.627, 0.573, 0.525, 0.458, #进入L2，等待帮助，人机交互20秒左右,目前26秒
                 ]
    Complexity.extend(random_vector(1, [0.447],[0.459], [20]))#到46秒

    Complexity.extend([0.446, 0.429, 0.408, 0.399, 0.388, 0.382, 0.375, 0.363, 0.352, 0.332,
                    0.329, 0.308, 0.357, 0.382, 0.403, 0.424, 0.462, 0.503, 0.548, 0.579,
                    0.602, 0.621, 0.658, 0.684, 0.714, 0.746])#到68豁然开朗

    Complexity.extend([0.747, 0.723, 0.731, 0.724, 0.707, 0.712, 0.705, 0.703, 0.692, 0.681,
                    0.693, 0.672, 0.683, 0.670, 0.658, 0.649, 0.637, 0.612, 0.571, 0.532,
                    0.492, 0.471, 0.462, 0.447, 0.454, 0.426])#到97回到L2
    
    Complexity.extend([0.437, 0.462, 0.471, 0.485, 0.513, 0.524, 0.541, 0.571, 0.591, 0.531,
                    0.572, 0.583, 0.569, 0.572, 0.590, 0.603, 0.614, 0.638, 0.625, 0.640,
                    0.671, 0.632, 0.653, 0.673, 0.703, 0.729, 0.731, 0.714, 0.746, 0.766,
                    0.778, 0.793, 0.813, 0.834, 0.866, 0.856])#从97回到133 L4

    Complexity.extend(random_vector(1, [0.889],[0.909], [26]))#到159秒
    print(len(Complexity))
    
    plt.plot(np.array(range(len(Intergrity))) + 1,Intergrity,color="red",linewidth=1,linestyle='-',label='Intergrity')
    plt.plot(np.array(range(len(Reachability))) + 1,Reachability,color="blue",linewidth=1,linestyle='-',label='Reachability')
    plt.plot(np.array(range(len(Complexity))) + 1,Complexity,color="green",linewidth=1,linestyle='-',label='Complexity')
    plt.plot(np.array(range(len(Turbulence))) + 1,Turbulence,color="magenta",linewidth=1,linestyle='-',label='Turbulence')
    
    #plt.rcParams['font.family'] = ['AR PL UMing CN']  # 用来正常显示中文标签
    #plt.rcParams['axes.unicode_minus']=False 
    plt.ylabel('System status value', fontsize = 16)
    plt.xlabel('Time(S)', fontsize = 16)
    plt.legend()


    plt.show()

def levelPlot():
    plt.figure(figsize=(12,6), dpi=160)
    
    plt.ylim(0, 5)
    plt.xlim(0, 175)
    plt.yticks([1, 2, 3, 4], ['L1', 'L2', 'L3', 'L4'], fontsize = 14)
    
    #实际的线
    t1 = 19
    t2 = 26
    t3 = 139
    t4  = 159
    x1 = []
    x1.extend([4] * (t1 - 0))
    x1.extend([3] * (t2 - t1))
    x1.extend([2] * (t3 - t2))
    x1.extend([4] * (t4 - t3))
    plt.plot(np.array(range(len(x1))) + 1, x1,color="blue",linewidth=1,linestyle='-',label='Actual level')

    #预测的线
    t5 = 68
    t6 = 86
    t7 = 122
    t8 = 133
    x2 = []
    x2.extend([4] * (t1 - 0))
    x2.extend([3] * (t2 - t1))
    x2.extend([2] * (t5 - t2))
    x2.extend([3] * (t6 - t5))
    x2.extend([2] * (t7 - t6))
    x2.extend([3] * (t8 - t7))
    x2.extend([4] * (t4 - t8))
    plt.plot(np.array(range(len(x2))) + 1, x2,color="red",linewidth=1,linestyle='--',label='Predicted level')


    #plt.rcParams['font.family'] = ['AR PL UMing CN']  # 用来正常显示中文标签
    plt.ylabel('Autonomy level category', fontsize = 16)
    plt.xlabel('Time(S)', fontsize = 16)
    plt.legend()


    plt.show()


def timePlot():
    plt.figure(figsize=(16,9), dpi=150)
    size = 3
    y1 = [1.834, 1.897, 1.9601]
    y2 = [1.917, 25.064, 21.91]
    y3 = [67.42, 80.28,   75.61]
    x = np.arange(size) + 1
    total_width, n = 0.7, 3     # 有多少个类型，只需更改n即可
    width = total_width / n
    x = x - (total_width - width) / 2

    plt.bar(x, y1,  width=width, label='Fully autonomous',color='red')
    plt.bar(x + width, y2, width=width, label='Variable autonomy',color='deepskyblue')
    plt.bar(x + 2 * width, y3, width=width, label='Fully manual', color='green')

    
    plt.text(1 - 0.2333, y1[0]+0.05, '%.3f' % y1[0], ha='center', va= 'bottom',fontsize=16)
    plt.text(1, y2[0]+0.05, '%.3f' % y2[0], ha='center', va= 'bottom',fontsize=16) 
    plt.text(1 + 0.2333, y3[0]+0.05, '%.3f' % y3[0], ha='center', va= 'bottom',fontsize=16) 

    plt.text(2 - 0.2333, y1[1]+0.05, '%.3f' % y1[1], ha='center', va= 'bottom',fontsize=16)
    plt.text(2, y2[1]+0.05, '%.3f' % y2[1], ha='center', va= 'bottom',fontsize=16) 
    plt.text(2 + 0.2333, y3[1]+0.05, '%.3f' % y3[1], ha='center', va= 'bottom',fontsize=16) 

    plt.text(3 - 0.2333, y1[2]+0.05, '%.3f' % y1[2], ha='center', va= 'bottom',fontsize=16)
    plt.text(3, y2[2]+0.05, '%.3f' % y2[2], ha='center', va= 'bottom',fontsize=16) 
    plt.text(3 + 0.2333, y3[2]+0.05, '%.3f' % y3[2], ha='center', va= 'bottom',fontsize=16) 

    plt.ylim(0, 90)
    plt.xlim(0.4, 3.8)
    plt.xticks([1, 2, 3],['a Simple scene', 'b Occluded scene', 'c Edge scene'], fontsize = 16)
    plt.legend(loc="upper right")  # 防止label和图像重合显示不出来
    #plt.rcParams['font.family'] = ['AR PL UMing CN']  # 用来正常显示中文标签
    plt.ylabel('Time(S)', fontsize = 16)
    #plt.xlabel('场景')

    #plt.title("title")
    plt.show()


if __name__=="__main__":
    #改为六个参数的形式，好改一些

    
    #区间测试
    hardware = [1, [0.299999], [0.99999999], [100]]
    env      = [4, 
                  [0.99999, 0.678, 0.808, 0.909],
                  [0.999999, 0.702, 0.828, 0.920], 
                  [20, 20, 30, 30]]
    jounce   = [1, 
                  [0.95123],
                  [0.95989], 
                  [100]]
    target   = [2, 
                 [0.899991, 0.4432], 
                 [0.9999999, 0.4921], 
                 [80, 20]]
    necognize= [2, 
                 [0.99990, 0.232], 
                 [0.9999992, 0.324], 
                 [80, 20]]
    path     = [2, 
                 [0.7860, 0.30],
                 [0.9370, 0.62],
                 [30, 70]]

    param_list = [hardware, env, jounce, target, necognize, path]


    mat = random_matrix(param_list)


    recognizePlot()
    navigationPlot()
    levelPlot()
    timePlot()
    barPlot()
    status_list =  [[1, 0.6078, 0.3761, 0.54, 0.2823]]#[integrity, complexity, turbulence, reachability] #压力值未加
    autonomy_level(status_list)
    #开始可视化数据
    #plot_result()


