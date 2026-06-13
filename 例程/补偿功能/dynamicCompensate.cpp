
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：动态补偿示例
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

#define CRD_AXIS_NUM_X             1
#define CRD_AXIS_NUM_Y             2
#define COMPENSATE_Z               3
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
 * @brief 建立插补坐标系，压入数据点并启动插补运动
 * @param core 插补坐标系所在的核号
 * @param crd 插补坐标系号
 * @param fifo 插补坐标系缓存区号
 * @return 0表示成功，非0表示失败
*/
short CrdMotion(short core,short crd,short fifo)
{
    short rtn;
    TCrdPrm crdPrm;                    // 插补坐标系参数
    // 建立插补坐标系
    memset(&crdPrm,0,sizeof(crdPrm));  // 将结构体参数全部初始化为0
    crdPrm.dimension = 2;              // 二维坐标系
    crdPrm.profile[0] = CRD_AXIS_NUM_X;// x轴，此处为规划器1为坐标系的x轴
    crdPrm.profile[1] = CRD_AXIS_NUM_Y;// y轴，此处为规划器2为坐标系的y轴
    crdPrm.synVelMax = 500;            // 最大合成速度，单位：脉冲/ms
    crdPrm.synAccMax = 10;             // 最大合成加速度，单位：脉冲/ms^2
    crdPrm.evenTime = 0;               // 最小匀速时间，单位：ms
    crdPrm.setOriginFlag = 0;          // 坐标系原点设置标志，0：使用当前规划位置作为坐标系原点
                                       //                     1：使用crdPrm.originPos[8]中设置的位置作为坐标系原点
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
    long endPos[2];                  // 插补数据段目标位置
    double synVel;                     // 插补数据段合成目标速度
    double synAcc;                     // 插补数据段合成加速度
    endPos[0] = 0;                     // 初始化x轴插补数据段目标位置为0
    endPos[1] = 0;                     // 初始化y轴插补数据段目标位置为0
    synVel = 1;                      // 插补数据段合成目标速度，单位：mm/s
    synAcc = 5;                       // 插补数据段合成目标加速度，单位：mm/s^2

    // 压直线插补数据
    endPos[0] = 600;
    endPos[1] = 0;
    rtn = GTN_LnXY(core,crd,endPos[0],endPos[1],synVel,synAcc,0,fifo);
    // 启动插补运动
    rtn = GTN_CrdStart(core,1<<(crd-1),fifo<<(crd-1));
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_CrdStart",rtn);
    }
    return rtn;
}

/**
 * @brief 在运动过程中实时更新补偿值
 * 
 * @param core              核号
 * @param dcIndex           动态补偿索引
 * @param moveAxis1         动态补偿参考轴1索引
 * @param moveAxis2         动态补偿参考轴2索引
 * @param compensateAxis    动态补偿值叠加轴索引
 * @return 
*/
short DynamicCompensateImmediately(short core,short dcIndex, short moveAxis1, short moveAxis2, short compensateAxis)
{
    short rtn;
    short crdRun;                      // 插补坐标系的运动状态
    long crdExecuteSegNum;             // 插补段号
    double crdPos[2];                  // 插补轴位置
    short crd;                         // 插补坐标系号
    short fifo;                        // 插补数据使用的缓冲区号

    crd = 1;                           // 指定测试的插补坐标系号为1
    fifo = 0;                          // 指定测试的插补坐标系缓冲区号为0
    TDynamicCompensateParameter dcPrm;
    memset(&dcPrm, 0, sizeof(dcPrm));

    // 使能动态补偿
    dcPrm.enable = 1;

    // 动态补偿参考轴数量为2
    // 表示根据2个参考轴的合成位移对补偿值进行插值
    dcPrm.dimension = 2;
    dcPrm.moveAxis1 = moveAxis1;
    dcPrm.moveAxis2 = moveAxis2;

    // 用运动轴的规划位置计算补偿量
    dcPrm.source = MC_PROFILE;

    // 动态补偿值叠加轴索引
    dcPrm.compensateAxis = compensateAxis;

    // 补偿值立即生效模式
    dcPrm.mode = 0;
    rtn = GTN_SetDynamicCompensateParameter(core,dcIndex, &dcPrm);
    if (0 != rtn)
    {
        return rtn;
    }

    // 根据moveAxis1的规划位置动态更新补偿值
    // 规划位置  0时，补偿值更新为30
    // 规划位置 70时，补偿值更新为10
    // 规划位置170时，补偿值更新为10
    // 规划位置470时，补偿值更新为20
    double compensatePos[]   = {  0, 70, 170, 470 };
    double compensateValue[] = { 30, 10,  10,  20 };

    // 计算补偿点数量
    short pointCount;
    pointCount = sizeof(compensateValue) / sizeof(double);

    // 补偿点索引
    short pointIndex;
    pointIndex = 0;

    TDynamicCompensatePoint point;
    memset(&point, 0, sizeof(point));

    // 补偿点的插值区间长度
    point.compensateDistance = 100;

    // 设置第1个补偿值
    point.compensateValue = compensateValue[pointIndex];
    rtn = GTN_SetDynamicCompensatePoint(core,dcIndex, &point);
    if (0 != rtn)
    {
        return rtn;
    }
    ++pointIndex;

    // 插补运动

    rtn = CrdMotion(core,crd,fifo);

    TDynamicCompensateStatus dcSts;
    do
    {
        // 读取坐标系运动状态
        rtn = GTN_CrdStatus(core,crd,&crdRun,&crdExecuteSegNum,fifo);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_CrdStatus",rtn);
        }
        // 读取运动位置
        rtn = GTN_GetCrdPos(core,crd,&crdPos[0]);
        if ( 0 != rtn )
        {
            return CommandHandler("GTN_GetCrdPos",rtn);
        }
        // 读取动态补偿状态
        rtn = GTN_GetDynamicCompensateStatus(core, dcIndex, &dcSts);
        if (pointIndex < pointCount)
        {
            // 检查moveAxis1是否到达指定规划位置
            if (dcSts.pos1 >= compensatePos[pointIndex])
            {
                // 更新当前规划位置对应的补偿值
                point.compensateValue = compensateValue[pointIndex];
                rtn = GTN_SetDynamicCompensatePoint(core,dcIndex, &point);
                if (0 != rtn)
                {
                    return rtn;
                }
                ++pointIndex;
            }
        }
        printf("crdRun = %d, compenValue = %lf,pointIndex = %d,xPos = %lf\r",crdRun,dcSts.compensateValue,pointIndex,crdPos[0]);
    } while ( 1 == crdRun );

    return rtn;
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

int _tmain(int argc, _TCHAR* argv[])
{
	short core =1;
	short rtn,axis,axisCount;
    // 初始化运动控制器
    // 开卡 + 初始化网络拓扑 + 初始化核1的1-8轴
    axis = 1;
    axisCount = 8;
    rtn = InitMc(core,axis,axisCount);
    if ( 0 != rtn )
    {
        return rtn;
    }
    // 轴上使能。如果需要测试实际驱动器、电机的运动，请将此注释代码打开
    /*rtn = GTN_AxisOn(core,COMPENSATE_Z);
    if (0 != rtn)
    {
        return CommandHandler("GTN_AxisOn", rtn);
    }*/

    //根据1,2轴的规划位置补偿3轴的位置,补偿间距为1000个脉冲
    rtn = DynamicCompensateImmediately(core, 1, CRD_AXIS_X, CRD_AXIS_Y,COMPENSATE_Z);
    if ( 0 != rtn )
    {
        return rtn;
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

