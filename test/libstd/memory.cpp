/// @file test/libstd/memory.cpp
/// @data 06/06/2016 22:23:53
/// @author Ambroise Leclerc
/// @brief BDD tests for <memory>
//
// Copyright (c) 2016, Ambroise Leclerc
//   All rights reserved.
//
//   Redistribution and use in source and binary forms, with or without
//   modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in
//     the documentation and/or other materials provided with the
//     distribution.
//   * Neither the name of the copyright holders nor the names of
//     contributors may be used to endorse or promote products derived
//     from this software without specific prior written permission.
//
//  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 'AS IS'
//  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
//  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//  POSSIBILITY OF SUCH DAMAGE.
#include "../libstd_harness/bdd.h"

#define __Mock_Mock__
#include <new> // placement new, which <memory> uses without including <new>

#include <memory>
#include <utility>

class MyClass {
public:
    MyClass(uint32_t id) : id(id) { instances++; }

    ~MyClass() { instances--; }

public:
    static uint8_t instances;
    uint32_t id;
};

uint8_t MyClass::instances = 0;
// using namespace etlTest::std;

const auto std_unique_ptr_scenario = bdd::scenario("std::unique_ptr", "[libstd][memory]", [] {
    bdd::given("0 class instances", [&] {
        MyClass::instances = 0;
        bdd::when("a unique_ptr is created", [&] {
            bdd::then("", [&] {
                auto obj = std::make_unique<MyClass>(123456);
                bdd::require(MyClass::instances == 1);
                auto obj2 = std::move(obj);
                bdd::require(MyClass::instances == 1);
                bdd::require(obj2->id == 123456);
            });
            bdd::require(MyClass::instances == 0);
        });
    });
});

const auto std_shared_ptr_scenario = bdd::scenario("std::shared_ptr", "[libstd][memory]", [] {
    bdd::given("A shared_ptr constructed by make_shared", [&] {
        MyClass::instances = 0;
        auto obj = std::make_shared<MyClass>(123456);
        bdd::require(MyClass::instances == 1);

        bdd::when("ptr is copied", [&] {
            auto obj2 = obj;
            bdd::then("both points to the same object", [&] {
                obj->id++;
                bdd::require(obj2->id == obj->id);
                bdd::require(obj.use_count() == 2);
            });
        });

        bdd::when("ptr is copied twice", [&] {
            auto obj2 = obj;
            auto obj3 = obj;
            bdd::then("references are counted and released correctly as owners give up their reference", [&] {
                bdd::require(obj.use_count() == 3);

                obj = nullptr;
                bdd::require(obj2.use_count() == 2);

                obj3.reset();
                bdd::require(!obj3);
                bdd::require(obj2.unique());
            });
        });

        bdd::when("ptr is copy-assigned", [&] {
            auto assignee = std::make_shared<MyClass>(654321);
            bdd::require(MyClass::instances == 2);

            assignee = obj;

            bdd::then("the previous pointee is released and ownership is shared", [&] {
                bdd::require(MyClass::instances == 1);
                bdd::require(assignee.get() == obj.get());
                bdd::require(assignee->id == obj->id);
                bdd::require(obj.use_count() == 2);
                bdd::require(assignee.use_count() == 2);
            });

            obj.reset();

            bdd::then("the assigned pointer keeps the managed object alive", [&] {
                bdd::require(!obj);
                bdd::require(assignee);
                bdd::require(assignee->id == 123456);
                bdd::require(assignee.use_count() == 1);
                bdd::require(MyClass::instances == 1);
            });
        });

        bdd::when("ptr is assigned to itself", [&] {
            obj = obj;

            bdd::then("ownership stays unchanged", [&] {
                bdd::require(obj);
                bdd::require(obj.unique());
                bdd::require(obj.use_count() == 1);
                bdd::require(MyClass::instances == 1);
            });
        });

        bdd::when("ptr is reset to nullptr", [&] {
            auto obj2 = obj;
            bdd::require(obj.use_count() == 2);

            obj.reset(nullptr);

            bdd::then("only that owner releases its reference", [&] {
                bdd::require(!obj);
                bdd::require(obj.use_count() == 0);
                bdd::require(obj2);
                bdd::require(obj2.use_count() == 1);
                bdd::require(MyClass::instances == 1);
            });

            obj2.reset();

            bdd::then("the last release destroys the object", [&] {
                bdd::require(!obj2);
                bdd::require(obj2.use_count() == 0);
                bdd::require(MyClass::instances == 0);
            });
        });

        bdd::when("ptrs are swapped", [&] {
            auto obj2 = std::make_shared<MyClass>(654321);
            auto obj3 = obj;
            bdd::require(obj.use_count() == 2);
            bdd::require(obj2.use_count() == 1);

            obj.swap(obj2);

            bdd::then("ownership and counts follow the handles", [&] {
                bdd::require(obj->id == 654321);
                bdd::require(obj.use_count() == 1);
                bdd::require(obj2->id == 123456);
                bdd::require(obj2.use_count() == 2);
                bdd::require(obj3.get() == obj2.get());
                bdd::require(MyClass::instances == 2);
            });
        });

        bdd::when("copies are created and destroyed across nested scopes", [&] {
            {
                auto obj2 = obj;
                bdd::require(obj.use_count() == 2);

                {
                    // NOLINTNEXTLINE(performance-unnecessary-copy-initialization): the copy is what is counted
                    auto obj3 = obj2;
                    bdd::require(obj.use_count() == 3);
                    bdd::require(obj3.use_count() == 3);
                }

                bdd::require(obj.use_count() == 2);
                obj2.reset();
                bdd::require(obj.use_count() == 1);
            }

            bdd::then("the managed object stays alive until the last owner releases it", [&] {
                bdd::require(obj);
                bdd::require(obj.unique());
                bdd::require(obj.use_count() == 1);
                bdd::require(MyClass::instances == 1);
            });
        });
    });

    bdd::given("A shared_ptr constructed from a null raw pointer", [&] {
        MyClass::instances = 0;
        std::shared_ptr<MyClass> obj(static_cast<MyClass *>(nullptr));

        bdd::then("it remains empty and does not create a control block", [&] {
            bdd::require(!obj);
            bdd::require(obj.use_count() == 0);
            bdd::require(MyClass::instances == 0);
        });
    });
    bdd::require(MyClass::instances == 0);
});

namespace {
struct Container {
    MyClass first;
    MyClass second;
    Container() : first(1), second(2) {}
};
} // namespace

const auto std_shared_ptr_aliasing_constructor_scenario = bdd::scenario("std::shared_ptr aliasing constructor", [] {
    bdd::given("A shared_ptr owning a Container with two MyClass members", [&] {
        MyClass::instances = 0;
        auto owner = std::make_shared<Container>();
        bdd::require(MyClass::instances == 2);

        bdd::when("an aliasing shared_ptr is built pointing at a member of owner", [&] {
            std::shared_ptr<MyClass> alias(owner, &owner->second);

            bdd::then("it points at the sub-object but shares ownership with owner", [&] {
                bdd::require(alias.get() == &owner->second);
                bdd::require(alias->id == 2);
                bdd::require(owner.use_count() == 2);
                bdd::require(alias.use_count() == 2);
            });

            bdd::then("releasing owner keeps the aliased sub-object alive", [&] {
                owner.reset();
                bdd::require(MyClass::instances == 2);
                bdd::require(alias->id == 2);
                bdd::require(alias.use_count() == 1);

                alias.reset();
                bdd::require(MyClass::instances == 0);
            });
        });
    });
    bdd::require(MyClass::instances == 0);
});
