
// 该例程仅用于功能演示，请保证安全的情况下使用

// 测试功能：相同Event挂接不同的Task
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
    short eventIndex,taskIndex1,taskIndex2,linkIndex1,linkIndex2;
    TEvent event;
    TTaskSetDoBit task1,task2;
    TEventStatus eventSts;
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
    memset(&event,0,sizeof(TEvent));
    memset(&task1,0,sizeof(TTaskSetDoBit));
    memset(&task2,0,sizeof(TTaskSetDoBit));
    memset(&eventSts,0,sizeof(TEventStatus));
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

    event.loop = 0;
    event.var.type = WATCH_VAR_GPI;
    event.var.index = 1;
    event.condition = WATCH_CONDITION_EQ;
    event.value = 0;

    task1.doType = MC_GPO;
    task1.doIndex = 1;
    task1.doValue = 0;
    task1.mode = TASK_SET_DO_BIT_MODE_NONE;

    task2.doType = MC_GPO;
    task2.doIndex = 2;
    task2.doValue = 0;
    task2.mode = TASK_SET_DO_BIT_MODE_NONE;
    // 增加1个event
    rtn = GTN_AddEvent(core,&event,&eventIndex);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddEvent",rtn);
    }
    // 增加2个task
    rtn = GTN_AddTaskPro(core,TASK_SET_DO_BIT,&task1,&taskIndex1);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddTaskPro",rtn);
    }
    rtn = GTN_AddTaskPro(core,TASK_SET_DO_BIT,&task2,&taskIndex2);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddTaskPro",rtn);
    }
    //分别将event和task与task2连接在一起创建link1和link2
    rtn = GTN_AddEventTaskLink(core,eventIndex,taskIndex1,&linkIndex1);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddEventTaskLink",rtn);
    }
    rtn = GTN_AddEventTaskLink(core,eventIndex,taskIndex2,&linkIndex2);
    if ( 0 != rtn )
    {
        return CommandHandler("GTN_AddEventTaskLink",rtn);
    }
    // 使能event
    rtn = GTN_EventOn(core,eventIndex,1);
    if( CMD_SUCCESS != rtn )
    {
        return CommandHandler("GTN_EventOn",rtn);
    }
    // 等待event1和event2触发
    do 
    {   
        rtn= GTN_GetEventStatus(core,eventIndex,&eventSts);
        if( CMD_SUCCESS != rtn )
        {
            return CommandHandler("GTN_GetEventStatus",rtn);
        }
        printf("event触发状态 = %d\r",eventSts.eventHit);
    } while (0 == eventSts.eventHit);

    // 关闭event
    rtn = GTN_EventOff(core,eventIndex,1);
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

