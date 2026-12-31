"""Offline Motor-35 netlist and timing study. No USB, GPIO, CAN or firmware writes."""
from pathlib import Path
import json, sys, re, hashlib
OUT=Path(__file__).resolve().parent
BASE=OUT.parents[1]
sys.path.insert(0,str(BASE/'gripper_v4s_design/power'))
import altium_audit as aa
pcb=aa.getf('motor35','.PcbDoc')
d=aa.pc('motor35')
assert d['U3'][0]=='STM32F103CBT6'
power=['VCC_IN','VCC_IN','CAN_L','CAN_H','PGND','PGND']
p3=['GND','SWCLK','SWDIO','GND','UART1_TX','UART1_RX']
for k,wanted in [('P1',power),('P2',power),('P3',p3)]:
    assert [d[k][2][str(i)] for i in range(1,7)]==wanted
assert all(d['U3'][2][x]=='NC' for x in ['18','19'])
assert d['T2'][2]['0']=='VCC_3V3'
traffic={}
for p,pin,name in [('5','42','UART1_TX'),('6','43','UART1_RX')]:
    endpoints=sorted([f'{c}.{idx}' for c,(_,_,nets) in d.items() for idx,v in nets.items() if v==name])
    assert endpoints==['P3.'+p,'U3.'+pin]
    traffic[name]=endpoints
nettable=[a['NAME'] for a in aa.objs(pcb,'Nets6')]
assert not [n for l,i,n,x,y in aa.pads(pcb) if i==65535 and n!=65535 and nettable[n] in traffic]
fw=aa.root.parent/'2.Firmware'/'dummy-35motor-fw'
def src(k):return (fw/k).read_text(encoding='utf8')
us=src('Core/Src/usart.c')
assert all(k in us for k in ['PB6     ------> USART1_TX','PB7     ------> USART1_RX','RetargetInit(&huart1)','HAL_UART_Receive_DMA(&huart1','__HAL_AFIO_REMAP_USART1_ENABLE()'])
main=src('Core/Src/main.c')
assert 'MX_USART1_UART_Init();' in main and 'RCC_PLL_MUL6' in main and 'APB1CLKDivider = RCC_HCLK_DIV2' in main
assert 'motor.Tick20kHz();' in src('UserApp/main.cpp') and 'HAL_TIM_Base_Start_IT(&htim4)' in src('UserApp/main.cpp')
assert 'Tim4Callback20kHz();' in src('Core/Src/stm32f1xx_it.c')
hse=int(re.search(r'define\s+HSE_VALUE\s+(\d+)U',src('Core/Inc/stm32f1xx_hal_conf.h'))[1])
timer=src('Core/Src/tim.c')
def get(k):return int(re.search(r'htim4\.Init\.'+k+r'\s*=\s*(\d+)',timer)[1])
div=get('Prescaler')+1
step=get('Period')+1
tick=hse*6//div
assert tick==1_000_000 and step==50 and 'htim4.Init.CounterMode = TIM_COUNTERMODE_UP' in timer
cycle=tick//50//step
assert cycle==400
dmatext='\n'.join(p.read_text(encoding='utf8',errors='ignore') for f in ['Core','Port','UserApp','Ctrl'] for p in (fw/f).rglob('*') if p.suffix in ['.cpp','.h','.c','.hpp'])
dma=sorted(set(int(n)for n in re.findall(r'\.Instance\s*=\s*DMA1_Channel(\d+)',dmatext)))
assert dma==[1,4,5] and 'DMA1_Channel7' not in dmatext and 'TIM4_REMAP' not in dmatext
assert 'id == 0 || id == boardConfig.canNodeId' in src('Core/Src/can.c')
assert 'case 0x02:  // Do Calibration' in src('UserApp/protocols/interface_can.cpp')
assert 'motorJ[6] = new CtrlStepMotor(_hcan, 6' in (BASE/'K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.cpp').read_text(encoding='utf8')
# Theoretical model only. No real timer is configured. Test a finite block of next-CCR2
# values, including a final zero and one-slot shadow-register latency.
def segment(width):
    return [min(step,max(0,width-i*step)) for i in range(41)]
def frame(width):
    active=0
    trace=[]
    for value in segment(width):
        trace.append(active)
        active=value
    assert active==0
    return trace+[0]*(cycle-len(trace))
for us_sample in [0]+list(range(700,2001)):
    seq=frame(us_sample)
    assert len(seq)==400 and sum(seq)==us_sample and seq[0]==seq[-1]==0
    firstlow=False
    for n in seq[1:]:
        assert 0<=n<=step
        if firstlow: assert n==0
        if n<step:firstlow=True
for x in (1100,1501,2000):
    wave=frame(x)
    assert wave.count(50)==x//50
    if x%50: assert wave[1+x//50]==x%50
for w in [[1100,2000,0],[2000,1100,0],[1501,0,2000],[0,0,0]]:
    seq=[v for x in w for v in frame(x)]
    assert len(seq)==1200 and sum(seq)==sum(w)
    assert [i for i,v in enumerate(seq) if v>0 and seq[i-1]==0]==[i*400+1 for i,x in enumerate(w) if x]
report={'scope':'offline only, never tested on the installed board','pcb_file':str(pcb.relative_to(BASE)),
        'pcb_sha256':hashlib.sha256(pcb.read_bytes()).hexdigest(),'p3':p3,'net_endpoints':traffic,
        'HSE_Hz':hse,'psc':div-1,'arr':step-1,'TIM4_counter_Hz':tick,'TIM4_update_Hz':tick//step,
        'dma1_configured_channels':dma,'candidate_only':'TIM4_UP / DMA1 channel 7 to TIM4_CCR2, PB7',
        'servo_frame_us':step*cycle,'slots_per_frame':cycle,'ideal_pulses_tested':1301,'zero_case':True,'frame_sequences':4,
        'not_verified':['physical P3 access','existing cable compatibility','firmware version of each driver','PWM startup behavior','DMA contention','actual clock','load or axis safety']}
(OUT/'audit.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf8')
print(json.dumps(report,indent=1,ensure_ascii=False))
