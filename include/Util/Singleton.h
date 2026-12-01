#pragma once

template<typename T>
class Singleton {
public:
    static T& GetInstance() {
        static T instance;
        return instance;
    }

    Singleton(const Singleton&) = delete;
    Singleton& operator=(const Singleton&) = delete;

protected:
    Singleton() = default;
    ~Singleton() = default;
};

/*
Usage:
class XDrive : public Singleton<XDrive> {
    friend class Singleton<XDrive>;

public:
    void Initialize();
private:
    XDrive();

};
*/