uint8[16] old_key        # 经 uwb 写入时须等于当前锁定密钥，经串口写入时不校验
uint8[16] new_key        # 全零表示解锁；只能在 uwb 通信已加密时设置
