
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：3D补偿示例
// 测试平台：网络型运动控制器
// 测试环境：Windows
// 测试流程：
//           （1）初始化控制器
// 注意事项：
//           （1）本例程使用的“例程专用.xml”、“例程专用.cfg”，仅用于本例程
//           （2）实际使用时，需要使用MotionStudio生成网络配置xml

#include "stdafx.h"

// 加载固高运动控制库头文件
#include "gxn.h"
// 动态加载固高运动控制gxn.lib库
#pragma comment(lib,"gxn.lib")

#define CRD_AXIS_NUM_X                1
#define CRD_AXIS_NUM_Y                2
#define CRD_AXIS_NUM_Z                3
#define COMPENSATE_AXIS               4
/**
 * @brief 指令出错打印函数
 * @param command 打印信息字符串
 * @param error 错误码
 * @return 错误码
*/
short CommandHandler(char *command ,short error)
{
	printf("%s = %d\n", command, error);
    getchar();

    return error;
}

/**
 * @brief 根据refAxis1、refAxis2、refAxis3轴的规划位置补偿compensateAxis轴的位置
 * @param core              核索引
 * @param compensateAxis    补偿轴索引
 * @param refAxis1          参考轴索引1
 * @param refAxis2          参考轴索引2
 * @param refAxis3          参考轴索引3
 * @param step              补偿点间距
 * @param extend            1表示自动扩展补偿区域
 * @return 
*/
int Compensate3D(short core,unsigned short compensateAxis, unsigned short refAxis1, unsigned short refAxis2, unsigned short refAxis3,long step, short extend)
{
    short rtn;
    short tableIndex;
    tableIndex = 1;

    TCompensate3DTable table;
    memset(&table, 0, sizeof(table));

    // 构造一个2×2×2的三维补偿表
    table.count[0] = 2;                             // X轴方向补偿点数
    table.count[1] = 2;                             // Y轴方向补偿点数
    table.count[2] = 2;                             // Z轴方向补偿点数

    // 三维补偿表的起点为（0，0，0）
    table.posBegin[0] = 0;                          // 补偿区域X轴起点
    table.posBegin[1] = 0;                          // 补偿区域Y轴起点
    table.posBegin[2] = 0;                          // 补偿区域Z轴起点

    // 设置三维补偿表X、Y、Z方向的补偿点间距
    table.step[0] = step;                           // 补偿区域X轴方向补偿点间距
    table.step[1] = step;                           // 补偿区域Y轴方向补偿点间距
    table.step[2] = step;                           // 补偿区域Z轴方向补偿点间距

    int pointIndex;
    pointIndex = 0;

    // 补偿点的存储空间，如果补偿点数量超过512，需要相应增大
    TCompensate3DPoint pointArray[512];
    memset(&pointArray[0], 0, sizeof(pointArray));

    // 设置P1点补偿值
    pointArray[pointIndex].pointIndex[0] = 1;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 1;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 1;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = 0;          // 补偿值
    ++pointIndex;

    // 设置P2点补偿值
    pointArray[pointIndex].pointIndex[0] = 1;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 1;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 2;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = 10;         // 补偿值
    ++pointIndex;

    // 设置P3点补偿值
    pointArray[pointIndex].pointIndex[0] = 1;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 2;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 1;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = -20;        // 补偿值
    ++pointIndex;

    // 设置P4点补偿值
    pointArray[pointIndex].pointIndex[0] = 1;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 2;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 2;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = -30;        // 补偿值
    ++pointIndex;

    // 设置P5点补偿值
    pointArray[pointIndex].pointIndex[0] = 2;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 1;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 1;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = 10;         // 补偿值
    ++pointIndex;

    // 设置P6点补偿值
    pointArray[pointIndex].pointIndex[0] = 2;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 1;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 2;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = 20;         // 补偿值
    ++pointIndex;

    // 设置P7点补偿值
    pointArray[pointIndex].pointIndex[0] = 2;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 2;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 1;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = 20;         // 补偿值
    ++pointIndex;

    // 设置P8点补偿值
    pointArray[pointIndex].pointIndex[0] = 2;       // 补偿点X轴索引
    pointArray[pointIndex].pointIndex[1] = 2;       // 补偿点Y轴索引
    pointArray[pointIndex].pointIndex[2] = 2;       // 补偿点Z轴索引
    pointArray[pointIndex].pad1 = 0;                // 保留参数，必须为0
    pointArray[pointIndex].pointValue = 30;         // 补偿值
    ++pointIndex;

    // 设置三维补偿表的补偿范围和补偿点
    rtn = GTN_SetCompensate3DTable(/*核号*/core,
        /*补偿表索引*/tableIndex, 
        /*三维补偿表的补偿范围*/&table,
        /*三维补偿表的补偿点*/&pointArray[0], /*补偿点数量*/pointIndex,
        /*是否自动扩展补偿区域*/extend);
    if (CMD_SUCCESS != rtn)
    {
         return CommandHandler("GTN_SetCompensate3DTable",rtn);
    }

    TCompensate3D compensate3D;
    memset(&compensate3D, 0, sizeof(compensate3D));

    // 1：使能三维补偿
    compensate3D.enable = 1;

    // 三维补偿表索引
    compensate3D.tableIndex = tableIndex;

    // 三维补偿参考轴类型
    compensate3D.axisType[0] = MC_PROFILE;
    compensate3D.axisType[1] = MC_PROFILE;
    compensate3D.axisType[2] = MC_PROFILE;

    // 三维补偿参考轴索引
    compensate3D.axisIndex[0] = refAxis1;
    compensate3D.axisIndex[1] = refAxis2;
    compensate3D.axisIndex[2] = refAxis3;

    // 打开3D补偿，将补偿值叠加到profile
    rtn = GTN_SetCompensate3D(/*核号*/core,
        /*补偿轴索引*/compensateAxis, 
        /*参考轴类型和索引*/&compensate3D);
    if (CMD_SUCCESS != rtn)
    {
        return CommandHandler("GTN_SetCompensate3D",rtn);
    }
    
    return 0;
}
/**
 * @brief 初始化运动控制器（开卡 + 初始化网络拓扑 + 初始化轴）
 * @param core 需要初始化的核号，从1开始
 * @param axis 需要初始化的轴起始索引，从1开始
 * @param axisCount 需要初始化的轴数量，从起始索引axis开始计数，必须大于0
 * @return 0表示初始化成功，非0表示初始化失败
*/
short InitMc(short core,short axis,short axisCount)
{
    short rtn;
    short overTime;
    long status;

    // 打开运动控制器
    rtn = GTN_OpenCard(CHANNEL_PCIE,NULL,NULL);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_OpenCard",rtn);
    }
    printf("Open Card Success !\n");
    // 初始化网络
    // 注意：（1）“例程专用.xml”仅用于本例程
    //       （2）实际使用时，需要使用MotionStudio生成对应的网络配置文件
    // overTime：网络初始化超时时间，单位：秒
    overTime = 120;
    rtn = GTN_NetInit(NET_INIT_MODE_XML_STRICT,"例程专用.xml",overTime,&status);
    if ( 0 != rtn )
    {
        printf("status = %d\n",status);
        return CommandHandler("GTN_NetInit",rtn);
    }
    printf("Init Net Success !\n");

    // 加载配置文件到控制器
    // 注意：（1）“例程专用.cfg”仅用于本例程
    //       （2）实际使用时，需要使用MotionStudio生成对应的配置文件
    rtn = GTN_LoadConfig(core,"例程专用.cfg");
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_LoadConfig(\"例程专用.cfg\")",rtn);
    }

    // 清除轴状态
    rtn = GTN_ClrSts(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_ClrSts",rtn);
    }
    // 清除位置
    rtn = GTN_ZeroPos(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_ZeroPos",rtn);
    }

    printf("Init Mc Config Success !\n");

    return rtn;
}
/**
 * @brief 建立插补坐标系，压入数据点并启动插补运动
 * @param core 插补坐标系所在的核号
 * @param crd 插补坐标系号
 * @param fifo 插补坐标系缓存区号
 * @return 0表示成功，非0表示失败
*/
short CrdMotion(short core,short crd,short fifo)
{
    short rtn;
    TCrdPrm crdPrm;                              // 插补坐标系参数
    // 建立插补坐标系
    memset(&crdPrm,0,sizeof(crdPrm));            // 将结构体参数全部初始化为0
    crdPrm.dimension = 3;                        // 二维坐标系
    crdPrm.profile[0] = CRD_AXIS_NUM_X;          // x轴，此处为规划器1为坐标系的x轴
    crdPrm.profile[1] = CRD_AXIS_NUM_Y;          // y轴，此处为规划器2为坐标系的y轴
    crdPrm.profile[2] = CRD_AXIS_NUM_Z;          // z轴，此处为规划器3为坐标系的z轴
    crdPrm.synVelMax = 500;                      // 最大合成速度，单位：脉冲/ms
    crdPrm.synAccMax = 10;                       // 最大合成加速度，单位：脉冲/ms^2
    crdPrm.evenTime = 0;                         // 最小匀速时间，单位：ms
    crdPrm.setOriginFlag = 0;                    // 坐标系原点设置标志，0：使用当前规划位置作为坐标系原点
                                                 // 1：使用crdPrm.originPos[8]中设置的位置作为坐标系原点
    rtn = GTN_SetCrdPrm(core,crd,&crdPrm);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCrdPrm",rtn);
    }
    // 清空插补缓冲区
    rtn = GTN_CrdClear(core,crd,fifo);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdClear",rtn);
    }
    long endPos[3];                              // 插补数据段目标位置
    double synVel;                               // 插补数据段合成目标速度
    double synAcc;                               // 插补数据段合成加速度
    endPos[0] = 0;                               // 初始化x轴插补数据段目标位置为0
    endPos[1] = 0;                               // 初始化y轴插补数据段目标位置为0
    endPos[2] = 0;                               // 初始化z轴插补数据段目标位置为0
    synVel = 1;                                  // 插补数据段合成目标速度，单位：mm/s
    synAcc = 5;                                  // 插补数据段合成目标加速度，单位：mm/s^2

    // 压直线插补数据
    endPos[0] = 2000;
    endPos[1] = 2000;
    endPos[2] = 2000;
    rtn = GTN_LnXYZ(core,crd,endPos[0],endPos[1],endPos[2],synVel,synAcc,0,fifo);
    // 启动插补运动
    rtn = GTN_CrdStart(core,1<<(crd-1),fifo<<(crd-1));
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdStart",rtn);
    }
    return rtn;
}
int _tmain(int argc, _TCHAR* argv[])
{
	short core =1;
	short rtn,axis,axisCount;
    double compensateValue;            // 读取的补偿值
    short crdRun;                      // 插补坐标系的运动状态
    long crdExecuteSegNum;             // 插补段号
    double crdPos[3];                  // 插补轴位置
    short crd;                         // 插补坐标系号
    short fifo;                        // 插补数据使用的缓冲区号

    crd = 1;                           // 指定测试的插补坐标系号为1
    fifo = 0;                          // 指定测试的插补坐标系缓冲区号为0
    // 初始化运动控制器
    // 开卡 + 初始化网络拓扑 + 初始化核1的1-8轴
    axis = 1;
    axisCount = 8;
    rtn = InitMc(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return rtn;
    }
    // 轴上使能，3D补偿功能的补偿轴必须上使能。如果需要测试实际驱动器、电机的运动，请将此注释代码打开
    rtn = GTN_AxisOn(core,COMPENSATE_AXIS);
    if (0 != rtn)
    {
        return CommandHandler("GTN_AxisOn", rtn);
    }

    //根据1,2轴的规划位置补偿3轴的位置,补偿间距为1000个脉冲
    rtn = Compensate3D(core, COMPENSATE_AXIS, CRD_AXIS_X, CRD_AXIS_Y,CRD_AXIS_Z, 1000, 1);
    if ( 0 != rtn )
    {
        return rtn;
    }
    // 1,2轴插补运动
    rtn = CrdMotion(core,crd,fifo);
    if ( 0 != rtn )
    {
        return rtn;
    }
    do 
    {  
        // 读取坐标系运动状态
        rtn = GTN_CrdStatus(core,crd,&crdRun,&crdExecuteSegNum,fifo);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_CrdStatus",rtn);
        }
        // 运动过程中读取补偿值
        rtn = GTN_GetCompensate3DValue(core,COMPENSATE_AXIS,&compensateValue);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetCompensate3DValue",rtn);
        }
        // 读取运动位置
        rtn = GTN_GetCrdPos(core,crd,&crdPos[0]);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetCrdPos",rtn);
        }
        printf("crdRun = %d, compenValue = %lf,xPos = %lf, yPos = %lf, zPos = %lf\r",crdRun,compensateValue,crdPos[0],crdPos[1],crdPos[2]);
    } while ( 1 == crdRun );

     printf("\n");

	//关闭控制器
	rtn = GTN_Close();
	if (CMD_SUCCESS != rtn)
	{
		return CommandHandler("GTN_Close",rtn);
	}

	printf("Press Any Key To Exit !\n");
    getchar();

	return 0;
}

