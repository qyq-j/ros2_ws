#include <px4_slam_cpp/mission_order.hpp>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>

using namespace inspection_scene;
using Costs=std::vector<std::vector<double>>;
static double length(const Costs &costs,const std::vector<size_t> &order) {
    size_t previous=0;double result=0;
    for(size_t point:order){result+=costs[previous][point+1];previous=point+1;}
    return result+costs[previous][0];
}
static void checked(const Costs &costs) {
    auto result=optimizeMissionOrder(costs);
    assert(result.optimal&&result.method=="held_karp");
    std::vector<size_t> permutation(costs.size()-1);std::iota(permutation.begin(),permutation.end(),0);
    auto sorted=result.indices;std::sort(sorted.begin(),sorted.end());assert(sorted==permutation);
    double oracle=std::numeric_limits<double>::infinity();
    do{oracle=std::min(oracle,length(costs,permutation));}while(std::next_permutation(permutation.begin(),permutation.end()));
    assert(std::abs(result.length_m-oracle)<1e-8);
    assert(std::abs(result.length_m-length(costs,result.indices))<1e-8);
    assert(result.length_m<=result.recorded_length_m+1e-8);
}
int main() {
    std::mt19937 generator(20261111);std::uniform_int_distribution<int> distance(1,60);
    for(size_t n=1;n<=8;++n)for(int repeat=0;repeat<8;++repeat) {
        Costs costs(n+1,std::vector<double>(n+1,0));
        for(size_t i=0;i<=n;++i)for(size_t j=0;j<=n;++j)if(i!=j)costs[i][j]=distance(generator);
        checked(costs); // Includes asymmetric/non-Euclidean obstacle-route costs.
    }
    // Nearest neighbour chooses 1 -> 2 -> 3, whose return is expensive.
    Costs counterexample{{0,1,4,2},{1,0,1,2},{4,1,0,1},{20,2,1,0}};
    checked(counterexample);
    auto result=optimizeMissionOrder(counterexample);
    assert(result.length_m<23&&result.indices!=std::vector<size_t>({0,1,2}));
    assert(optimizeMissionOrder(Costs{{0}}).indices.empty());
    Costs ties(5,std::vector<double>(5,1));for(size_t i=0;i<5;++i)ties[i][i]=0;
    assert(optimizeMissionOrder(ties).indices==std::vector<size_t>({0,1,2,3}));
    checked(Costs(4,std::vector<double>(4,0))); // Coincident tasks remain distinct visits.
    const double inf=std::numeric_limits<double>::infinity();
    checked(Costs{{0,1,inf,1},{1,0,1,inf},{inf,1,0,1},{1,inf,1,0}});
    auto rejected=[](const Costs &costs,size_t limit=18) {
        try{optimizeMissionOrder(costs,limit);}catch(const std::exception&){return true;}return false;
    };
    assert(rejected({{0,inf},{inf,0}})&&rejected({{0,-1},{1,0}}));
    assert(rejected({{0,NAN},{1,0}})&&rejected({{0,1},{1}})&&rejected({}));
    assert(rejected({{0}},0)&&rejected({{0}},51));
    assert(rejected(Costs(20,std::vector<double>(20,0))));
    Costs maximum(19,std::vector<double>(19,1));for(size_t i=0;i<19;++i)maximum[i][i]=0;
    assert(optimizeMissionOrder(maximum).length_m==19);
    for(size_t tasks:{size_t{19},size_t{50}}) {
        const size_t count=tasks+1,step=count==20?3:2;
        constexpr double pi=3.14159265358979323846;
        Costs ring(count,std::vector<double>(count,0));
        for(size_t i=0;i<count;++i)for(size_t j=i+1;j<count;++j) {
            const double a=2*pi*((i*step)%count)/count,b=2*pi*((j*step)%count)/count;
            ring[i][j]=ring[j][i]=std::hypot(std::cos(a)-std::cos(b),std::sin(a)-std::sin(b));
        }
        const auto large=optimizeMissionOrder(ring,50,2.);
        const double perimeter=2*count*std::sin(pi/count);
        assert(large.indices.size()==tasks&&std::abs(large.length_m-perimeter)<1e-6);
        assert(!large.optimal&&large.method=="multistart_2opt");
        assert(large.length_m<large.recorded_length_m-1);
        std::cout<<"PASS fast multi-start/2-opt "<<tasks<<"-task tour matches known convex-polygon perimeter\n";
    }
    std::cout<<"PASS exact closed tours match exhaustive permutations for 1..8 tasks; return cost, non-Euclidean/asymmetric costs, stable ties, duplicates, unreachable routes and resource limits\n";
}
