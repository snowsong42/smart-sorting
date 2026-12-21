"""Host-only replay. Build the actual C++ control flow with simulated motion and I2C."""
from pathlib import Path
import sys, subprocess, tempfile

HERE = Path(__file__).resolve().parent
SRC = HERE.parents[1]/"src"
CAM = HERE.parents[3]/"MaixCam/Double_Check3"
sys.path.insert(0,str(CAM))
import vision_proto as protocol
from catalog_transport import CatalogTransport
from inspection import Inspection
from vision import SHAPES

# First round, shuffled. The same shape can belong to either color.
# 数字是用旧固定映射编码的“类型”（1-3 红、4-6 蓝，%3 对应形状），不是实际盒号。
BATCH_TYPES = [3, 4, 2, 6, 1, 5, 4, 3, 5, 1, 6, 2]

def assign_boxes(types):
    """新分盒逻辑：本批按类型首次出现顺序分配 1、2、3… 号盒。"""
    seen = {}
    boxes = []
    for kind in types:
        if kind not in seen:
            seen[kind] = len(seen) + 1
        boxes.append(seen[kind])
    return boxes

BATCH_BOXES = assign_boxes(BATCH_TYPES)

def build(tmp):
    for stub in ("Wire.h","Arduino.h","Servo.h","Adafruit_NeoPixel.h"):
        (tmp/stub).touch()
    (tmp/"stm32h7xx_hal.h").write_text(
        "#pragma once\n"
        "#define RCC_FLAG_PORRST 1\n#define RCC_FLAG_BORRST 2\n"
        "#define RCC_FLAG_PINRST 3\n#define RCC_FLAG_SFTRST 4\n"
        "#define RCC_FLAG_IWDG1RST 5\n#define RCC_FLAG_WWDG1RST 6\n"
        "#define RCC_FLAG_LPWR1RST 7\n"
        "#define __HAL_RCC_GET_FLAG(flag) false\n"
        "#define __HAL_RCC_CLEAR_RESET_FLAGS() ((void)0)\n"
        "#define SCB_CCR_DC_Msk 16\n#define SCB_CCR_IC_Msk 18\n"
        "#define RCC_AHB1ENR_USB2OTGFSEN (1u<<31)\n"
        "#define __DSB() ((void)0)\n#define __ISB() ((void)0)\n"
        "#define __disable_irq() ((void)0)\n#define __enable_irq() ((void)0)\n"
        "inline void HAL_DeInit(){}\ninline void HAL_RCC_DeInit(){}\n"
        "inline void SCB_DisableDCache(){}\ninline void SCB_DisableICache(){}\n"
        "inline void NVIC_SystemReset(){}\n"
        "inline void __set_CONTROL(uint32_t){}\ninline void __set_MSP(uint32_t){}\n"
        "struct HalRcc{uint32_t AHB1ENR;};inline HalRcc halRcc;"
        "inline HalRcc*const RCC=&halRcc;\n"
        "struct HalScb{uint32_t CCR,VTOR;};inline HalScb halScb;"
        "inline HalScb*const SCB=&halScb;\n"
        "struct HalMpu{uint32_t CTRL;};inline HalMpu halMpu;"
        "inline HalMpu*const MPU=&halMpu;\n"
        "struct HalNvic{uint32_t ICER[8],ICPR[8];};inline HalNvic halNvic;"
        "inline HalNvic*const NVIC=&halNvic;\n"
        "struct HalSysTick{uint32_t CTRL,LOAD,VAL;};inline HalSysTick halSysTick;"
        "inline HalSysTick*const SysTick=&halSysTick;\n",
        encoding="utf-8")
    init=tmp/"startup.exe"
    subprocess.run(["g++","-std=c++17","-I",str(tmp),"-I",str(SRC),
                    str(HERE/"startup_test.cpp"),"-o",str(init)],check=True)
    subprocess.run([str(init)],check=True)
    screen=SRC.parent/"ui"/"Plugin"/"Page0000.cfg"
    cfg=screen.read_text(encoding="utf-8")
    assert cfg.count("button_")==2 and ",0x000D," in cfg
    assert len(list(screen.parent.glob("Page*.cfg")))==1
    for i in range(12):
        assert f"icon_{i}:0xFFFF,2,0x{0x140+i:04X}," in cfg
    print("PASS startup combinations, retry, STOP, REAL screen binding")
    seek = tmp/"grip_seek_test.exe"
    subprocess.run(["g++","-std=c++17","-I",str(tmp),"-I",str(SRC),
                    str(HERE/"grip_seek_test.cpp"),"-o",str(seek)],check=True)
    subprocess.run([str(seek)],check=True)
    print("PASS grip seek judge replay (no progress, thresholds, isolation)")
    # 上位机反馈总开关：双模式回放（比赛版业务 TX=0；调试版输出可解析、
    # 拥塞不挂死、Diag 行与丢弃计数）。调试版临时切换 config.h 后还原。
    hf = tmp/"host_feedback_contest.exe"
    subprocess.run(["g++","-std=c++17","-I",str(tmp),"-I",str(SRC),
                    str(HERE/"host_feedback_test.cpp"),"-o",str(hf)],check=True)
    subprocess.run([str(hf)],check=True)
    config = SRC/"config.h"
    original = config.read_text(encoding="utf-8")
    try:
        config.write_text(original.replace(
            "constexpr bool hostFeedback = false;",
            "constexpr bool hostFeedback = true;"), encoding="utf-8")
        hfd = tmp/"host_feedback_debug.exe"
        subprocess.run(["g++","-std=c++17","-I",str(tmp),"-I",str(SRC),
                        str(HERE/"host_feedback_test.cpp"),"-o",str(hfd)],check=True)
    finally:
        config.write_text(original, encoding="utf-8")
    subprocess.run([str(hfd)],check=True)
    print("PASS host feedback dual-mode replay (contest TX=0, debug parseable)")
    crc8 = tmp/"crc8_test.exe"
    subprocess.run(["g++","-std=c++17","-I",str(tmp),"-I",str(SRC),
                    str(HERE/"crc8_test.cpp"),"-o",str(crc8)],check=True)
    subprocess.run([str(crc8)],check=True)
    exe=tmp/"verify.exe"
    subprocess.run(["g++","-std=c++17","-I",str(tmp),"-I",str(SRC),
                    str(HERE/"simulation.cpp"),"-o",str(exe)],check=True)
    return exe

class Bus:
    def __init__(self):
        self.reply=None
        self.packet=None
    def write_packet(self,data):
        assert self.packet is None
        self.packet=data
        return True
    def read_reply(self):
        return self.reply

def simulate(exe,scenario,shape=1):
    with subprocess.Popen([str(exe),scenario],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                          text=True) as process:
        try:
            run(process,scenario,shape)
        finally:
            process.stdin.close()
            process.wait(timeout=5)
            assert process.returncode==0,process.returncode

def run(process,scenario,shape):
    bus=Bus()
    link=CatalogTransport(bus,2,lambda message:None)
    cam=Inspection(link)
    # The preview previously locked an unrelated item.
    for _ in range(4):
        cam.observe("OK",("cylinder","red"),.99,(90,50,100,100))
    assert cam.latch.locked
    def exchange(owner=0,packet=b""):
        line=(str(owner)+" "+packet.decode()) if packet else ""
        print(line,file=process.stdin,flush=True)
        output=process.stdout.readline()
        assert output,scenario
        first,second,status=output.strip().split("|")
        bus.reply=protocol.parse_reply(second.encode())
        return protocol.parse_reply(first.encode()),status.split()
    tray,status=exchange()
    boxes=[]
    inspection_rounds=set()
    original_scan=None
    for i in range(1000):
        phase,count,grabs,drops,homes,pushes,box,x,y,stage=map(int,status[:10])
        failure=status[10] if len(status)>10 else ""
        if len(boxes)<count:
            boxes.append(box)
        # omega once publishes D in the same tick that it enters Done.
        if tray and tray["type"]=="D" and tray["result"]==0:
            assert tray["scan"]==original_scan, (tray["scan"],original_scan)
            original_scan=None
        if phase in (6,7):
            break
        if tray and tray["type"] in ("R","Q","D"):
            seq=tray["scan"]
            if tray["type"]=="R":
                tray,status=exchange(1,protocol.frame("S",1,seq,0))
            elif tray["type"]=="D":
                tray,status=exchange(1,protocol.frame("K",1,seq,tray["result"]))
            else:
                empty=scenario=="batch" and count>=len(BATCH_TYPES)
                packets=[("B",1,seq,int(not empty),int(empty))]
                if not empty:
                    assert original_scan is None, "Cam1 catalog replaced during inspection"
                    original_scan=seq
                    packets.append(("T",1,seq,1,2260,1985,2,1,90))
                packets.append(("E",1,seq,int(not empty)))
                for packet in packets:
                    tray,status=exchange(1,protocol.frame(*packet))
                    assert tray["type"]=="A" and tray["code"]==0
        if scenario!="offline":
            link.next_io=0
            cam.poll()
            if bus.packet:
                tray,status=exchange(2,bus.packet)
                bus.packet=None
            if cam.scan is not None:
                occupied=bool(stage)
                if occupied:
                    assert (x,y)==(600,1950)
                    inspection_rounds.add(cam.scan)
                if scenario=="occupied":
                    assert occupied, "unexpected initial Cam2 scan"
                if occupied:
                    expected_type=BATCH_TYPES[count] if scenario=="batch" else 3+shape
                    label=SHAPES[(expected_type-1)%3]
                    color="red" if expected_type<=3 else "blue"
                    if scenario=="unstable" or (scenario=="retry" and len(inspection_rounds)==1):
                        cam.observe("UNCERTAIN",(label,color),.61,(60,70,80,90))
                    else:
                        cam.observe("OK",(label,color),.92,(60,70,80,90))
                else:
                    cam.observe("EMPTY",None,0,None)
        tray,status=exchange()
    else:
        raise AssertionError((scenario,status))
    if scenario in ("stop","stop_recheck"):
        assert phase==6 and count==0 and grabs==1 and failure=="operator_stop",status
    elif scenario in ("stale","excess"):
        assert phase==6 and failure=="release_unconfirmed",status
        assert (count,grabs,drops,homes,x,y)==(0,1,1,0,1350,1950),status
    elif scenario=="release":
        assert phase==6 and failure=="release_unconfirmed",status
        assert (count,grabs,drops,homes,x,y)==(0,1,0,1,1350,1950),status
    else:
        expected_boxes=BATCH_BOXES if scenario=="batch" else [1]
        expected_count=len(expected_boxes)
        expected_pushes=expected_boxes.count(5)
        assert phase==7 and count==expected_count and pushes==expected_pushes,status
        assert grabs==drops==count*2-expected_pushes,status
        assert homes==expected_count-expected_pushes+int(scenario=="release_rebase"),status
        assert (x,y)==(1500,50) and original_scan is None,status
        assert not stage,status
        # Cam1 fixture always reports a cylinder. Only fallback should use it.
        if scenario in ("offline","unstable"):
            assert boxes==expected_boxes,boxes
            if scenario=="unstable": assert len(inspection_rounds)>=3
        else:
            assert boxes==expected_boxes,boxes
        if scenario=="retry": assert len(inspection_rounds)==2
    print("PASS",scenario,shape,boxes,failure,"pushes",pushes,"stage",stage)

if __name__=="__main__":
    with tempfile.TemporaryDirectory() as root:
        exe=build(Path(root))
        for shape in (1,2,3):
            simulate(exe,"once",shape)
        for case in ("batch","retry","occupied","unstable","offline","stop","release","release_rebase",
                     "overshoot","reopen","late","stale","excess","stop_recheck"):
            simulate(exe,case)
