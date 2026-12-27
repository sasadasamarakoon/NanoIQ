#pragma once
// PBCH and SIB1 run sequentially and never retain a burst between calls.
namespace nanoiq {
struct C {
    float x,y;
    C operator+(C b) const {return {x+b.x,y+b.y};}
    C operator-(C b) const {return {x-b.x,y-b.y};}
    C operator*(C b) const {return {x*b.x-y*b.y,x*b.y+y*b.x};}
    C operator*(float b) const {return {x*b,y*b};}
    C conj() const {return {x,-y};}
    float power() const {return x*x+y*y;}
};
extern int offsetHz;
extern C bb[2048];
}
