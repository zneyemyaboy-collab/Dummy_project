"""Compile the candidate code against test doubles. No hardware access."""
import tempfile
from candidate import patch, SRC
from motor_model import HERE,sha,read,os,subprocess,write

def function(src,key):
    start=src.index(key)
    return src[start:src.index('\n}',start)+2]

def test_candidate():
    s=(SRC/'Robot/instances/dummy_robot.cpp').read_text('utf8')
    build=read(HERE/'candidate_build.json')
    assert s==patch()[1] and sha(SRC/'Robot/instances/rest_start.h')==build['overlay']
    assert sha(SRC/'Robot/instances/dummy_robot.cpp')==build['cpp']
    source=(HERE/'fake_drive.hpp').read_text('utf8')
    source+='\n'+function(s,'void DummyRobot::SetEnable(')
    source+='\n'+function(s,'void DummyRobot::MoveJoints(')
    source+='\n'+(HERE/'guard_tests.cpp').read_text('utf8')
    result={}
    with tempfile.TemporaryDirectory() as temp:
        from pathlib import Path
        cpp=Path(temp)/'test.cpp'
        exe=Path(temp)/'test.exe'
        cpp.write_text(source,encoding='utf8')
        for option in ('-O2','-Ofast'):
            subprocess.run([os.environ.get('HOST_CXX','g++'),'-std=c++17','-Wall','-Wextra',option,
                '-static','-I',str(SRC/'Robot'),str(cpp),str(SRC/'Robot/instances/stream_controller.cpp'),
                '-o',str(exe)],check=True,timeout=80)
            task=subprocess.run([str(exe)],text=True,capture_output=True,timeout=10)
            assert task.returncode==0,task.stderr
            print(option,task.stdout.strip())
            result[option]=task.stdout.strip()
    write(HERE/'guard_test_result.json',result)

if __name__=='__main__':test_candidate()
