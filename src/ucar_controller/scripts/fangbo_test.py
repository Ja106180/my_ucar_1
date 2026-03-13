import time
print(time.time())

T = 5 # T = 2s

while 1:
    t = time.time()
    OUT = int(2*t/T)%2
    print("OUT = %f, t = %f"%(OUT,t))
    time.sleep(0.1) # 休眠1秒