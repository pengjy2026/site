
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：路径补偿示例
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

#define CRD_AXIS_X             1                 // 坐标系X轴序号
#define CRD_AXIS_Y             2                 // 坐标系Y轴序号
#define CRD_AXIS_Z             3                 // 坐标系Z轴序号
#define CRD_AXIS_A             4                 // 坐标系A轴序号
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
 * @brief 建立插补坐标系，并且初始化前瞻，压数据并启动运动
 * @param core 插补坐标系所在的核号
 * @param crd 插补坐标系号
 * @param fifo 插补坐标系缓存区号
 * @return 0表示成功，非0表示失败
*/
short CrdMotion(short core,short crd,short fifo)
{
    short rtn;
    short i;
    TCrdPrm crdPrm;                    // 插补坐标系参数

    EMachineMode machineMode;          // 插补坐标系机床模式
    TLookAheadParameter laPrm;         // 前瞻参数
    short motionMode;                  // 前瞻运行模式
    
    
    // 建立插补坐标系
    memset(&crdPrm,0,sizeof(crdPrm));  // 将结构体参数全部初始化为0
    crdPrm.dimension = 4;              // 4维坐标系
    crdPrm.profile[0] = CRD_AXIS_X;    // x轴，此处为规划器1为坐标系的x轴
    crdPrm.profile[1] = CRD_AXIS_Y;    // y轴，此处为规划器2为坐标系的y轴
    crdPrm.profile[2] = CRD_AXIS_Z;    // z轴，此处为规划器3为坐标系的x轴
    crdPrm.profile[3] = CRD_AXIS_A;    // a轴，此处为规划器4为坐标系的y轴
    crdPrm.synVelMax = 5000;            // 最大合成速度，单位：脉冲/ms
    crdPrm.synAccMax = 5000;             // 最大合成加速度，单位：脉冲/ms^2
    crdPrm.evenTime = 0;               // 最小匀速时间，单位：ms
    crdPrm.setOriginFlag = 0;          // 坐标系原点设置标志，0：使用当前规划位置作为坐标系原点
                                       //                     1：使用crdPrm.originPos[8]中设置的位置作为坐标系原点
    rtn = GTN_SetCrdPrm(core,crd,&crdPrm);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCrdPrm",rtn);
    }

    // 建立前瞻坐标系
    machineMode = NORMAL_THREE_AXIS;   // 标准三轴机床模式
    rtn = GTN_SetupLookAheadCrd(core,crd,machineMode);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetupLookAheadCrd",rtn);
    }

    // 初始化前瞻参数
    memset(&laPrm,0,sizeof(laPrm));    // 将结构体参数全部初始化为0
    laPrm.lookAheadNum = 200;          // 前瞻段数，前瞻工作区每攒够当前数量的运动段就会进行一次预处理，输出处理后的数据
    laPrm.time = 0.005;                // 时间常数，单位：ms
    laPrm.radiusRatio = 1.5;           // 曲率限制调节系数
    for (i=0;i<8;++i)                  // 数据索引，i=0表示x轴，i=1表示y轴，i=7表示w轴
    {
        laPrm.vMax[i] = 500;           // 当前轴最大速度限制，单位：mm/s
        laPrm.aMax[i] = 500;           // 当前轴最大加速度限制，单位：mm/s^2
        laPrm.DVMax[i] = 500;          // 当前轴在时间常数内最大速度变化量
        laPrm.scale[i] = 1000;         // 当前轴当量，单位：脉冲/mm
        laPrm.axisRelation[i] = i+1;   // 一般按此配置，无需修改
    }
    motionMode = 0;                    // 保留参数，必须为0
                                       // TPreStartPos为保留参数，必须为NULL
    rtn = GTN_InitLookAheadEx(core,crd,&laPrm,fifo,motionMode,NULL);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_InitLookAheadEx",rtn);
    }

    // 清空插补缓冲区
    rtn = GTN_CrdClear(core,crd,fifo);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdClear",rtn);
    }
    double endPos[4];                  // 插补数据段目标位置
    double synVel;                     // 插补数据段合成目标速度
    double synAcc;                     // 插补数据段合成加速度
    long segNum;                       // 插补数据段用户段号
    short override2;                   // 插补运动倍率选择标志

    endPos[0] = 0;                     // 初始化x轴插补数据段目标位置为0
    endPos[1] = 0;                     // 初始化y轴插补数据段目标位置为0
    endPos[2] = 0;                     // 初始化z轴插补数据段目标位置为0
    endPos[3] = 0;                     // 初始化a轴插补数据段目标位置为0
    synVel = 500;                      // 插补数据段合成目标速度，单位：mm/s
    synAcc = 50;                       // 插补数据段合成目标加速度，单位：mm/s^2
    segNum = 0;                        // 初始化插补数据段段号为0
    override2 = 0;                     // 插补运动倍率选择标志，0：选择第一个倍率，1：选择第二个倍率

    // 压直线插补数据
    endPos[0] = 10.0;
    endPos[1] = 0.0;
    endPos[2] = 0.0;
    endPos[3] = 0.0;
    segNum += 1;
    rtn = GTN_LnXYZAEx(core,crd,endPos[0],endPos[1],endPos[2],endPos[3],synVel,synAcc,segNum,override2,fifo);
    endPos[0] = 20.0;
    endPos[1] = 0.0;
    endPos[2] = 0.0;
    endPos[3] = 0.0;
    segNum += 1;
    rtn += GTN_LnXYZAEx(core,crd,endPos[0],endPos[1],endPos[2],endPos[3],synVel,synAcc,segNum,override2,fifo);
    endPos[0] = 20.0;
    endPos[1] = 10.0;
    endPos[2] = 0.0;
    endPos[3] = 0.0;
    segNum += 1;
    rtn += GTN_LnXYZAEx(core,crd,endPos[0],endPos[1],endPos[2],endPos[3],synVel,synAcc,segNum,override2,fifo);
    endPos[0] = 10.0;
    endPos[1] = 0.0;
    endPos[2] = 0.0;
    endPos[3] = 0.0;
    segNum += 1;
    rtn += GTN_LnXYZAEx(core,crd,endPos[0],endPos[1],endPos[2],endPos[3],synVel,synAcc,segNum,override2,fifo);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_LnXYZAEx",rtn);
    }
    // 将数据压入运动控制器
    do 
    {
        rtn = GTN_CrdDataEx(core,crd,NULL,fifo);
        if ( 0 == rtn )
        {
            break;
        }
        if ( 1 != rtn )
        {
            return CommandHandler("GTN_CrdDataEx",rtn);
        }
    } while ( 1 == rtn );

    // 启动插补运动
    rtn = GTN_CrdStart(core,1<<(crd-1),fifo<<(crd-1));
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdStart",rtn);
    }
    printf("Start Crd Success !\n");
    return rtn;
}

/**
 * @brief 设置路径补偿参数并启动
 * @return 0表示成功，非0表示失败
*/
short PathCompensate(short core)
{
    // 路径补偿功能
    TCompensatePathPoint compPathPoint[100];
    short tableIndex = 1;
    short count;
    double offsetValue = 0;
    short index;
    short rtn;
    index = 0;
    compPathPoint[index].pos[0] = 10000;
    compPathPoint[index].pos[1] = 0;
    compPathPoint[index].compensateValue = 0;
    index++;
    compPathPoint[index].pos[0] = 20000;
    compPathPoint[index].pos[1] = 0;
    compPathPoint[index].compensateValue = 500;
    index++;
    compPathPoint[index].pos[0] = 20000;
    compPathPoint[index].pos[1] = 10000;
    compPathPoint[index].compensateValue = 1000;
    index++;
    compPathPoint[index].pos[0] = 10000;
    compPathPoint[index].pos[1] = 0;
    compPathPoint[index].compensateValue = 1500;
    count = index + 1;
    rtn = GTN_SetCompensatePathTable(core,tableIndex, &compPathPoint[0], count);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCompensatePathTable",rtn);
    }
    TCompensatePathParameter compPathPrm;
    TCompensatePathParameter readCompPathPrm;
    rtn = GTN_GetCompensatePathParameter(core, CRD_AXIS_Z, &readCompPathPrm);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_GetCompensatePathParameter",rtn);
    }

    TCompensatePathStatus compPathSts;
    rtn = GTN_GetCompensatePathStatus(core, CRD_AXIS_Z, &compPathSts);

    compPathPrm.tableIndex = tableIndex;
    compPathPrm.axisType[0] = MC_ENCODER;
    compPathPrm.axisType[1] = MC_ENCODER;
    compPathPrm.axisIndex[0] = 1;
    compPathPrm.axisIndex[1] = 2;
    compPathPrm.reserve1[0] = 0;
    compPathPrm.reserve1[1] = 0;
    compPathPrm.reserve1[2] = 0;
    compPathPrm.compensateVelMax = 10;
    compPathPrm.offset[0] = 0;
    compPathPrm.offset[1] = 0;
    compPathPrm.approachRadius = 100;
    compPathPrm.workBand = 100;
    compPathPrm.workHeight = 0;
    compPathPrm.reserve2[0] = 0;
    compPathPrm.reserve2[1] = 0;
    // 设置路径补偿参数
    rtn = GTN_SetCompensatePathParameter(core, CRD_AXIS_Z, &compPathPrm);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_SetCompensatePathParameter",rtn);
    }
    rtn = GTN_GetCompensatePathParameter(core,CRD_AXIS_Z, &readCompPathPrm);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_GetCompensatePathParameter",rtn);
    }
    // 启动路径补偿
    rtn = GTN_StartCompensatePath(core, CRD_AXIS_Z);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_StartCompensatePath",rtn);
    }
    return 0;
}
int _tmain(int argc, _TCHAR* argv[])
{
	short core =1;
	short rtn,axis,axisCount;
    short crdRun;                      // 插补坐标系的运动状态
    long crdExecuteSegNum;             // 插补段号
    short crd;                         // 插补坐标系号
    short fifo;                        // 插补数据使用的缓冲区号
    double originPos[4];               // 插补坐标系各轴的位置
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

    // 轴上使能，如果需要测试实际驱动器、电机的运动，请将此注释代码打开
    /*rtn = GTN_AxisOn(core,CRD_AXIS_X);
    if (0 != rtn)
    {
        return CommandHandler("GTN_AxisOn", rtn);
    }
    rtn = GTN_AxisOn(core,CRD_AXIS_Y);
    if (0 != rtn)
    {
    return CommandHandler("GTN_AxisOn", rtn);
    rtn = GTN_AxisOn(core,CRD_AXIS_Z);
    if (0 != rtn)
    {
    return CommandHandler("GTN_AxisOn", rtn);
    }
    rtn = GTN_AxisOn(core,CRD_AXIS_A);
    if (0 != rtn)
    {
    return CommandHandler("GTN_AxisOn", rtn);
    }
    }*/
    // 设置路径补偿参数并启动
    rtn = PathCompensate(core);
    if ( 0 != rtn )
    {
        return rtn;
    }
    // 设置运动参数并启动
    rtn = CrdMotion(core, crd,fifo);
    if ( 0 != rtn )
    {
         return rtn;
    }
    TCompensatePathStatus compPathSts;           // 路径补偿状态
    do 
    {
        // 读取坐标系运动状态
        rtn = GTN_CrdStatus(core,crd,&crdRun,&crdExecuteSegNum,fifo);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_CrdStatus",rtn);
        }
        // 读取参考坐标系的各轴位置
        rtn = GTN_GetCrdPos(core,crd,originPos);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetCrdPos",rtn);
        }
        // 读取路径补偿的状态
        rtn = GTN_GetCompensatePathStatus(core,3, &compPathSts);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetCoordSyncCompValue",rtn);
        }
        printf("crdRun = %d,xPos = %lf, yPos = %lf, zPos = %lf, aPos = %lf,state=%d,val= %lf\r",crdRun,originPos[0],originPos[1],originPos[2],originPos[3],compPathSts.state,compPathSts.compensateValue);
    } while ( 1 == crdRun );

    rtn = GTN_StopCompensatePath(core,CRD_AXIS_Z);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_StopCompensatePath",rtn);
    }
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

