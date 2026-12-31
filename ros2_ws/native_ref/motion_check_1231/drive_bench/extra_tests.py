"""No-I/O boundary tests using the same supplementary witness compiled for the bench."""
from logic_lab import HERE,WORK,LAB,OUT,run,save,need,ROOT
def tests():
    results={}
    for flag in ['-O2','-Ofast']:
        exe=WORK/('witness'+flag+'.exe')
        run(['g++','-std=c++17','-DREF_RETURN_LAB=1','-static','-Wall','-Wextra',flag,'-I',LAB,
             '-I',ROOT/'K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances',HERE/'test_witness.cpp','-o',exe])
        results[flag]=run([exe]).strip()
        need(results[flag].startswith('PASS 36110 checks'),'incomplete numeric tests')
    save(OUT/'witness_tests.json',results)
    print(results)
if __name__=='__main__':tests()
