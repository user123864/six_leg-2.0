#!/bin/bash

check_and_add_dialout() {
    local user="$1"
    
    # 检查用户是否存在
    if ! id "$user" &>/dev/null; then
        echo "错误: 用户 $user 不存在"
        return 1
    fi
    
    # 检查是否已经在 dialout 组
    if id -nG "$user" | grep -q "dialout"; then
        echo "用户 $user 已经在 dialout 组中"
        return 0
    fi
    
    # 添加用户到 dialout 组
    echo "正在将用户 $user 添加到 dialout 组..."
    if sudo usermod -a -G dialout "$user"; then
        echo "✓ 添加成功"
        echo ""
        echo "重要提示:"
        echo "  组权限变更需要重新登录才能生效"
        echo "  请执行以下操作之一:"
        echo "  1. 注销并重新登录系统"
        echo "  2. 执行: newgrp dialout"
        echo "  3. 重启系统"
        return 0
    else
        echo "✗ 添加失败"
        return 1
    fi
}

# 主程序
main() {
    local target_user="${1:-$USER}"
    
    echo "=== 串口权限配置脚本 ==="
    echo "目标用户: $target_user"
    echo ""
    
    if [[ $EUID -eq 0 ]]; then
        echo "警告: 不建议以 root 用户运行此脚本"
        echo "请以普通用户身份运行"
        exit 1
    fi
    
    check_and_add_dialout "$target_user"
}

# 运行主程序
main "$@"