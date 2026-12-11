import redis
import json
import time
import sys

def connect_redis(host='localhost', port=6379, password=None, max_retries=3):
    """尝试连接Redis服务器"""
    print(f"正在连接Redis服务器 {host}:{port}")
    for i in range(max_retries):
        try:
            r = redis.Redis(
                host=host, 
                port=port, 
                password=password,
                decode_responses=True,
                socket_connect_timeout=5
            )
            r.ping()  # 测试连接
            print("Redis连接成功！")
            return r
        except redis.ConnectionError as e:
            print(f"连接尝试 {i+1}/{max_retries} 失败: {str(e)}")
            if i < max_retries - 1:
                print("3秒后重试...")
                time.sleep(3)
    return None

def send_command(task_id, action, params, redis_host='localhost', redis_port=6379, redis_password=None):
    # 连接到Redis
    r = connect_redis(redis_host, redis_port, redis_password)
    if r is None:
        print("无法连接到Redis服务器，请检查：")
        print("1. Redis服务器是否运行")
        print("2. 服务器地址和端口是否正确")
        print("3. 网络连接是否正常")
        return False
    
    try:
        # 构造命令
        command = {
            "taskID": task_id,
            "action": action,
            "params": params
        }
        
        # 发送命令
        r.set('arm_action_command', json.dumps(command))
        print(f"已发送命令: {json.dumps(command, ensure_ascii=False, indent=2)}")
        
        # 等待并获取结果
        retry_count = 0
        max_retries = 50  # 5秒超时
        while retry_count < max_retries:
            result = r.get('arm_action_result')
            if result:
                print("执行结果:", result)
                return True
            time.sleep(0.1)
            retry_count += 1
        
        print("等待结果超时")
        return False
        
    except Exception as e:
        print(f"发送命令时出错: {str(e)}")
        return False
    finally:
        r.close()

def print_usage():
    print("""
使用方法:
python3 send_command.py [Redis主机] [Redis端口] [任务ID] [动作类型] [参数]

动作类型:
1  - 机械臂home位置 (GO_HOME_POSITION)
2  - 机械臂安全位置 (GO_SAFE_POSITION)
3  - 抱取 (GRASP)
4  - 放置 (PLACE)
5  - 清除错误 (CLEAR_ERR)
6  - 进入拖动模式 (ENTER_DRAG_MODE)
7  - 获取当前位姿 (GET_CURRENT_POSE)
11 - 自动标定---头部到右臂的相机 (CALI_HEAD_TO_RIGHT_ARM)
12 - 自动标定---胸部到右臂的相机 (CALI_BODY_TO_RIGHT_ARM)
13 - 自动标定---头部到左臂的相机 (CALI_HEAD_TO_LEFT_ARM)
14 - 自动标定---胸部到左臂的相机 (CALI_BODY_TO_LEFT_ARM)

示例:
# 抱取动作 (action_type=3)
python3 send_command.py localhost 6379 001 3 '{"position":{"angle":30.0,"height":5.0}}'

# 回到安全位置 (action_type=2)
python3 send_command.py localhost 6379 001 2

# 获取当前位姿 (action_type=7)
python3 send_command.py localhost 6379 001 7
          
# python3 send_command.py localhost 6379 001 2 '{"boxId": 0}'
          
""")

if __name__ == "__main__":
    if len(sys.argv) == 1:
        # 如果没有参数，显示使用方法
        print_usage()
        sys.exit(1)
        
    # 获取命令行参数
    redis_host = sys.argv[1] if len(sys.argv) > 1 else 'localhost'
    redis_port = int(sys.argv[2]) if len(sys.argv) > 2 else 6379
    
    if len(sys.argv) <= 4:
        print("请指定动作类型！")
        print_usage()
        sys.exit(1)
        
    task_id = int(sys.argv[3])
    action = int(sys.argv[4])
    
    # 解析参数
    if len(sys.argv) > 5:
        try:
            params = json.loads(sys.argv[5])
        except json.JSONDecodeError:
            print("参数格式错误！请使用正确的JSON格式")
            sys.exit(1)
    else:
        params = {}
    
    # 发送命令
    success = send_command(task_id, action, params, redis_host, redis_port)
    if not success:
        sys.exit(1) 