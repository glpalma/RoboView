package com.glpalma.roboview

interface Platform {
    val name: String
}

expect fun getPlatform(): Platform
