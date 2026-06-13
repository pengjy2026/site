
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：不同Event挂接相同的Task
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

int _tmain(int argc, _TCHAR* argv[])
{
	short core =1;
	short rtn;
	long status;
    short overTime;
    short eventIndex1,eventIndex2,taskIndex,linkIndex1,linkIndex2;
    TEvent event1,event2;
    TTaskSetDoBit task;
    TEventStatus eventSts1,eventSts2;
	//打开控制器
	rtn = GTN_OpenCard(CHANNEL_PCIE,NULL,NULL);
	if (CMD_SUCCESS != rtn)
	{
		return CommandHandler("GTN_OpenCard",rtn);
	}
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
    //初始化变量
    memset(&event1,0,sizeof(TEvent));
    memset(&event2,0,sizeof(TEvent));
    memset(&task,0,sizeof(TTaskSetDoBit));
    memset(&eventSts1,0,sizeof(TEventStatus));
    memset(&eventSts2,0,sizeof(TEventStatus));
    //清除event，task和link信息
    rtn = GTN_ClearEvent(core);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_ClearEvent",rtn);
    }
    rtn = GTN_ClearTask(core);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_ClearTask",rtn);
    }
    rtn = GTN_ClearEventTaskLink(core);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_ClearEventTaskLink",rtn);
    }

    event1.loop = 0;
    event1.var.type = WATCH_VAR_GPI;
    event1.var.index = 1;
    event1.condition = WATCH_CONDITION_EQ;
    event1.value = 0;

    event2.loop = 0;
    event2.var.type = WATCH_VAR_GPI;
    event2.var.index = 2;
    event2.condition = WATCH_CONDITION_EQ;
    event2.value = 0;

    task.doType = MC_GPO;
    task.doIndex = 1;
    task.doValue = 0;
    task.mode = TASK_SET_DO_BIT_MODE_NONE;
    // 增加2个event
    rtn = GTN_AddEvent(core,&event1,&eventIndex1);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddEvent",rtn);
    }
    rtn = GTN_AddEvent(core,&event2,&eventIndex2);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddEvent",rtn);
    }
    // 增加2个task
    rtn = GTN_AddTaskPro(core,TASK_SET_DO_BIT,&task,&taskIndex);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddTaskPro",rtn);
    }
    //分别将event1和event2与task连接在一起创建link1和link2
    rtn = GTN_AddEventTaskLink(core,eventIndex1,taskIndex,&linkIndex1);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddEventTaskLink",rtn);
    }
    rtn = GTN_AddEventTaskLink(core,eventIndex2,taskIndex,&linkIndex2);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddEventTaskLink",rtn);
    }
    // 使能2个event
    rtn = GTN_EventOn(core,eventIndex1,2);
    if( CMD_SUCCESS != rtn )
    {
         return CommandHandler("GTN_EventOn",rtn);
    }
    // 等待event1和event2触发
    do 
    {   
        rtn= GTN_GetEventStatus(core,eventIndex1,&eventSts1);
        if( CMD_SUCCESS != rtn )
        {
            return CommandHandler("GTN_GetEventStatus",rtn);
        }
        rtn= GTN_GetEventStatus(core,eventIndex2,&eventSts2);
        if( CMD_SUCCESS != rtn )
        {
            return CommandHandler("GTN_GetEventStatus",rtn);
        }
        printf("事件1和2的触发状态 = %d,%d\r",eventSts1.eventHit,eventSts2.eventHit);
    } while (0 == (eventSts1.eventHit&eventSts2.eventHit));

    // 关闭2个event
    rtn = GTN_EventOff(core,eventIndex1,2);
    if( CMD_SUCCESS != rtn )
    {
        return CommandHandler("GTN_EventOn",rtn);
    }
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

